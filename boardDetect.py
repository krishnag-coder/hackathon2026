from collections import deque
from dataclasses import dataclass
from io import BytesIO
from itertools import combinations
from os import name as os_name
from pathlib import Path
from time import monotonic

import cv2
import numpy as np

from config import Config
from minimax import BLOCKED
from panTilt import FIRED, TIMEOUT, UNCONFIRMED
from turnLog import square_number

WINDOW = "Board Debug Overlay"
# The corrected image is 360 x 360 pixels, with nine equal 120 x 120 cells.
CELL_SIZE = 120
# Real squares are 30 cm, so the corrected image has 4 pixels per cm.
CELL_CM = 30.0
PIXELS_PER_CM = CELL_SIZE / CELL_CM
BOARD_SIZE = 3 * CELL_SIZE
STABLE_FRAMES = 3
FRAME_WINDOW = 5
PARTIAL_REPORT_INTERVAL = 0.5
GRID_HOLD_SECONDS = 0.35
SEARCH_INTERVAL = 0.15
CELL_HOLD_SECONDS = 0.5
GRID_CROSSINGS = np.float32([
    (CELL_SIZE, CELL_SIZE), (2 * CELL_SIZE, CELL_SIZE),
    (2 * CELL_SIZE, 2 * CELL_SIZE), (CELL_SIZE, 2 * CELL_SIZE),
])
GRID_BORDER = np.float32([(0, 0), (BOARD_SIZE, 0), (BOARD_SIZE, BOARD_SIZE), (0, BOARD_SIZE)])
GRID_DIVIDERS = np.float32([
    [(CELL_SIZE, 0), (CELL_SIZE, BOARD_SIZE)],
    [(2 * CELL_SIZE, 0), (2 * CELL_SIZE, BOARD_SIZE)],
    [(0, CELL_SIZE), (BOARD_SIZE, CELL_SIZE)],
    [(0, 2 * CELL_SIZE), (BOARD_SIZE, 2 * CELL_SIZE)],
])

DIVIDER_MARGIN = 15
OUTER_MARGIN = 4
OPEN_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
CLOSE_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

def exiter():
    print("[DEBUG] Exiting.")
    print("\n------------------------\n")


def classify_cell(mask):
    """Classify the main piece in a cell's foreground mask by its silhouette."""
    contours, hierarchy = cv2.findContours(
        mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE
    )
    if hierarchy is None:
        return "."

    parents = hierarchy[0, :, 3]
    height, width = mask.shape
    objects = []
    for index in np.flatnonzero(parents == -1):
        contour = contours[index]
        area = cv2.contourArea(contour)
        _, _, w, h = cv2.boundingRect(contour)
        # Tape, neighboring pieces and the back of the stand can appear along
        # a border. A piece in this cell spans its central region in both axes.
        if area < 0.06 * mask.size or w < 0.25 * width or h < 0.25 * height:
            continue
        moments = cv2.moments(contour)
        center_x, center_y = moments["m10"] / moments["m00"], moments["m01"] / moments["m00"]
        if 0.26 * width <= center_x <= 0.74 * width and 0.26 * height <= center_y <= 0.74 * height:
            objects.append((area, index, w, h))
    if not objects:
        return "."
    area, index, width, height = max(objects)
    outline = contours[index]

    if _has_ring_hole(contours, parents, index):
        return "O"

    # Look for the deep notches between the arms even when one arm is clipped.
    outline = cv2.approxPolyDP(outline, 0.009 * cv2.arcLength(outline, True), True)
    hull = cv2.convexHull(outline, returnPoints=False)
    if len(outline) >= 8 and len(hull) >= 4:
        try:
            defects = cv2.convexityDefects(outline, hull)
        except cv2.error:
            # Overlapping contours can be self-intersecting.
            defects = None
        if defects is not None:
            depths = defects.reshape(-1, 4)[:, 3] / 256
            deep_gaps = np.count_nonzero(depths > 0.16 * min(width, height))
            if deep_gaps >= 3 and area < 0.80 * cv2.contourArea(outline[hull[:, 0]]):
                return "X"

    return "O" if _has_clipped_ring(mask, contours, index) else "?"


def _has_ring_hole(contours, parents, index):
    outer = contours[index]
    area = cv2.contourArea(outer)
    x, y, width, height = cv2.boundingRect(outer)
    for hole_index in np.flatnonzero(parents == index):
        hole = contours[hole_index]
        left, top, w, h = cv2.boundingRect(hole)
        hole_area = cv2.contourArea(hole)
        if (
            hole_area > max(0.16 * area, 0.58 * w * h)
            and min(w, h) > 0.30 * min(width, height)
            and min(w, h) > 0.58 * max(w, h)
            and 0.22 * width <= left + w / 2 - x <= 0.78 * width
            and 0.22 * height <= top + h / 2 - y <= 0.78 * height
        ):
            return True
    return False


def _has_clipped_ring(mask, contours, index):
    """Recognize a ring whose inner hole is cut open by a cell boundary."""
    x, y, width, height = cv2.boundingRect(contours[index])
    if x > 0 and y > 0 and x + width < mask.shape[1] and y + height < mask.shape[0]:
        return False

    outline = np.zeros_like(mask)
    cv2.drawContours(outline, contours, index, 255, cv2.FILLED)
    bridged = False
    for edge in (outline[0], outline[-1], outline[:, 0], outline[:, -1]):
        pixels = np.flatnonzero(edge)
        if pixels.size and np.diff(pixels).max(initial=0) > 0.20 * min(width, height):
            edge[pixels[0]:pixels[-1] + 1] = 255
            bridged = True
    if not bridged:
        return False
    closed, hierarchy = cv2.findContours(outline, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    parents = hierarchy[0, :, 3]
    outer = np.flatnonzero(parents == -1)
    return any(_has_ring_hole(closed, parents, index) for index in outer)


def line_pairs(lines, minimum_gap):
    """Return candidate horizontal and vertical divider pairs, in that order.

    Input segments are (x1, y1, x2, y2) in image pixels. Returned lines use
    (slope, offset) with x and y swapped for vertical dividers. The minimum
    gap applies to the offsets of two lines in the same direction.
    """
    # Split shallow and steep segments into rows and columns. Represent each
    # line as y = slope*x + offset, swapping x and y for the column lines.
    groups = ([], [])
    for x1, y1, x2, y2 in lines:
        vertical = abs(y2 - y1) > abs(x2 - x1)
        if vertical:
            x1, y1, x2, y2 = y1, x1, y2, x2
        slope = (y2 - y1) / (x2 - x1)
        if abs(slope) > 0.55:
            continue
        offset = y1 - slope * x1
        midpoint = (x1 + x2) / 2
        group = groups[1 if vertical else 0]
        if len(group) < 15 and all(
            abs((slope - other_slope) * midpoint + offset - other_offset) > 4
            for other_slope, other_offset in group
        ):
            group.append((slope, offset))

    # Keep pairs with similar slopes and enough room for a cell between them.
    pairs_by_direction = []
    for group in groups:
        pairs = []
        for a, b in combinations(group, 2):
            # Put the top or left divider first in the pair.
            first, second = sorted((a, b), key=lambda line: line[1])
            slope_difference = abs(first[0] - second[0])
            gap = second[1] - first[1]
            if slope_difference < 0.22 and gap >= minimum_gap:
                pairs.append((first, second))
        pairs.sort(key=lambda pair: pair[0][1])
        pairs_by_direction.append(pairs)
    return pairs_by_direction


def find_grid(frame, include_lines=False):
    """Return the rectified board, optionally with its lines in the source frame."""
    crossings = _locate_grid(frame)
    if crossings is None:
        return None
    grid, to_image = _rectify(frame, crossings)
    if include_lines:
        return grid, _project(GRID_BORDER, to_image), _project(GRID_DIVIDERS, to_image)
    return grid


def _locate_grid(frame):
    for max_side, line_fraction, cell_fraction, votes in (
        (640, 0.13, 0.055, 28), (960, 0.09, 0.035, 19),
    ):
        for crossings in _grid_candidates_at_scale(frame, max_side, line_fraction, cell_fraction, votes):
            aligned = _align_grid(frame, crossings)
            if aligned is not None:
                return aligned
    return None


def _grid_candidates_at_scale(frame, max_side, line_fraction, cell_fraction, hough_votes):
    """Yield the strongest distinct sets of four intersections at this scale."""
    scale = min(1, max_side / max(frame.shape[:2]))
    search = cv2.resize(frame, None, fx=scale, fy=scale) if scale < 1 else frame
    gray = cv2.cvtColor(search, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    short_side = min(gray.shape)
    edges = cv2.Canny(gray, 45, 135)
    lines = cv2.HoughLinesP(
        edges, 1, np.pi / 180, hough_votes,
        minLineLength=max(20, int(short_side * line_fraction)),
        maxLineGap=max(6, int(short_side * 0.035)),
    )
    if lines is None:
        return

    lines = lines.reshape(-1, 4)
    lengths = ((lines[:, 2:] - lines[:, :2]) ** 2).sum(axis=1)
    rows, columns = line_pairs(lines[np.argsort(-lengths)], short_side * cell_fraction)
    if not rows or not columns:
        return

    # Each row pair crosses each column pair at four points. Solve their line
    # equations together using NumPy broadcasting to check all combinations.
    # The next arrays track row pair, column pair, row divider, and column divider.
    row_slope, row_offset = np.asarray(rows).transpose(2, 0, 1)
    col_slope, col_offset = np.asarray(columns).transpose(2, 0, 1)
    row_slope, row_offset = row_slope[:, None, :, None], row_offset[:, None, :, None]
    col_slope, col_offset = col_slope[None, :, None, :], col_offset[None, :, None, :]
    x = (col_slope * row_offset + col_offset) / (1 - row_slope * col_slope)
    y = row_slope * x + row_offset
    crossings = np.stack((x, y), axis=-1).reshape(-1, 4, 2)[:, [0, 1, 3, 2]]
    top_left, top_right, bottom_right, bottom_left = crossings.transpose(1, 0, 2)
    right = (top_right - top_left + bottom_right - bottom_left) / 2
    down = (bottom_left - top_left + bottom_right - top_right) / 2
    width, height = np.linalg.norm(right, axis=1), np.linalg.norm(down, axis=1)
    ratio = width / np.maximum(height, 1)
    plausible = (
        (width > short_side * cell_fraction) & (height > short_side * cell_fraction)
        & (ratio > 0.58) & (ratio < 1.72)
        & (right[:, 0] > 0) & (down[:, 1] > 0)
    )
    # A full board extends one more cell past the four inner crossings.
    outer = np.stack((
        top_left - right - down, top_right + right - down,
        bottom_right + right + down, bottom_left - right + down,
    ), axis=1)
    plausible &= (
        (outer >= -3).all(axis=(1, 2))
        & (outer < np.array(gray.shape[::-1]) + 3).all(axis=(1, 2))
    )
    crossings, right, down = crossings[plausible], right[plausible], down[plausible]
    if len(crossings) == 0:
        return

    # Real dividers have a dark stripe and lighter wood on both sides for
    # most of their span. This helps reject straight edges in the background.
    start = crossings[:, [0, 3, 0, 1]]
    steps = crossings[:, [1, 2, 3, 2]] - start
    across = np.stack((down, down, right, right), axis=1)
    along = np.linspace(-0.83, 1.83, 25)[None, None, :, None, None]
    offsets = np.array([-0.18, -0.05, 0, 0.05, 0.18])[None, None, None, :, None]
    samples = start[:, :, None, None] + steps[:, :, None, None] * along
    samples = np.rint(samples + across[:, :, None, None] * offsets).astype(int)
    sample_x = np.clip(samples[..., 0], 0, gray.shape[1] - 1)
    sample_y = np.clip(samples[..., 1], 0, gray.shape[0] - 1)
    tones = gray[sample_y, sample_x].astype(np.int16)
    contrast = np.minimum(tones[..., 0], tones[..., 4]) - tones[..., 1:4].min(axis=-1)
    coverage = (contrast >= 16).mean(axis=2)
    # A second board can be visible off to the side of the USB camera.
    # Prefer the larger, more central board once all four stripes are visible.
    center = crossings.mean(axis=1) / np.array(gray.shape[::-1])
    distance = np.linalg.norm(center - 0.5, axis=1)
    size = np.sqrt(np.linalg.norm(right, axis=1) * np.linalg.norm(down, axis=1)) / short_side
    weakest = coverage.min(axis=1)
    score = 0.75 * weakest + 0.55 * coverage.mean(axis=1) + 2.0 * size - 1.25 * distance
    eligible = np.flatnonzero(weakest >= 0.40)
    used = []
    for index in eligible[np.argsort(-score[eligible])]:
        candidate = crossings[index]
        if any(np.max(abs(candidate - other)) < 0.12 * short_side * size[index] for other in used):
            continue
        used.append(candidate)
        yield np.float32(candidate / scale)
        if len(used) == 4:
            return


def _rectify(frame, crossings):
    to_image = cv2.getPerspectiveTransform(GRID_CROSSINGS, crossings)
    grid = cv2.warpPerspective(
        frame, to_image, (BOARD_SIZE, BOARD_SIZE), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
    )
    return grid, to_image


def _project(points, to_image):
    projected = cv2.perspectiveTransform(points.reshape(1, -1, 2), to_image)
    return np.rint(projected).astype(np.int32).reshape(points.shape)


# Sample the tape between crossings and stay clear of both board ends.
_STRIPE_SAMPLES = np.arange(24, BOARD_SIZE - 24, 8)
_STRIPE_SAMPLES = _STRIPE_SAMPLES[
    (np.abs(_STRIPE_SAMPLES[:, None] - GRID_CROSSINGS[:2, 0]) > 25).all(axis=1)
]
_STRIPE_OFFSETS = np.arange(-21, 22)
_FIT_START, _FIT_END = np.where(_STRIPE_SAMPLES - _STRIPE_SAMPLES[:, None] >= CELL_SIZE)
_STRIPE_FIRST = _STRIPE_SAMPLES < CELL_SIZE
_STRIPE_LAST = _STRIPE_SAMPLES > 2 * CELL_SIZE


def _fit_stripe(integral, chroma, offset):
    """Fit a tape centerline from short cross-sections of the rectified board."""
    positions = offset + _STRIPE_OFFSETS[None, :]
    samples = _STRIPE_SAMPLES[:, None]
    center = (integral[positions + 7, samples] - integral[positions - 6, samples]) / 13
    before = (integral[positions - 11, samples] - integral[positions - 20, samples]) / 9
    after = (integral[positions + 21, samples] - integral[positions + 12, samples]) / 9
    contrast = np.minimum(before, after) - center
    peak = np.argmax(contrast - abs(_STRIPE_OFFSETS) * 0.08, axis=1)
    strength = contrast[np.arange(len(peak)), peak]
    centers = positions[0, peak]
    good = (strength >= 10) & (strength >= 0.095 * center[np.arange(len(peak)), peak])

    # A piece or a shadow can obscure individual samples. Find a straight line
    # supported by separated parts of the stripe before refining the fit.
    start, end = _FIT_START, _FIT_END
    slope = (centers[end] - centers[start]) / (_STRIPE_SAMPLES[end] - _STRIPE_SAMPLES[start])
    prediction = centers[start, None] + slope[:, None] * (_STRIPE_SAMPLES - _STRIPE_SAMPLES[start, None])
    inliers = (np.abs(centers - prediction) <= 3) & good
    # Both outer cells should contribute evidence. This also rejects the edge
    # of the stand, which can resemble a divider when the camera moves.
    spans_board = (inliers[:, _STRIPE_FIRST].sum(axis=1) >= 2) & (inliers[:, _STRIPE_LAST].sum(axis=1) >= 2)
    support = inliers.sum(axis=1) * (good[start] & good[end] & (abs(slope) < 0.13) & spans_board)
    best = support.argmax()
    if support[best] < len(_STRIPE_SAMPLES) * 0.4:
        return None
    use = inliers[best]
    line = np.polyfit(_STRIPE_SAMPLES[use], centers[use], 1)
    color = np.median(chroma[centers[use], _STRIPE_SAMPLES[use]])
    return line, color


def _align_grid(frame, crossings):
    grid, to_image = _rectify(frame, crossings)
    gray = cv2.cvtColor(grid, cv2.COLOR_BGR2GRAY)
    blue_excess = cv2.subtract(grid[:, :, 0], grid[:, :, 2], dtype=cv2.CV_16S)
    pairs = []
    colors = []
    for image, chroma in ((gray, blue_excess), (gray.T, blue_excess.T)):
        integral = cv2.integral(image)[:, 1:]
        stripes = [_fit_stripe(integral, chroma, offset) for offset in (CELL_SIZE, 2 * CELL_SIZE)]
        if any(stripe is None for stripe in stripes):
            return None
        lines, tint = zip(*stripes)
        pairs.append(lines)
        colors.extend(tint)

    # When the tape is visibly blue, require a similar tint on all four
    # dividers so a shadow or the edge of the stand cannot replace one.
    tape_color = np.median(colors)
    if tape_color > 12 and min(colors) < 0.40 * tape_color:
        return None

    rows, columns = np.asarray(pairs)
    row_slope, row_offset = rows.T
    col_slope, col_offset = columns.T
    x = (col_slope * row_offset[:, None] + col_offset) / (1 - row_slope[:, None] * col_slope)
    y = row_slope[:, None] * x + row_offset[:, None]
    corrected = np.float32(np.stack((x, y), axis=-1).reshape(4, 2)[[0, 1, 3, 2]])
    if np.max(abs(corrected - GRID_CROSSINGS)) > 26:
        return None
    return cv2.perspectiveTransform(corrected[None], to_image)[0]


def read_board(image):
    """Read X, O, empty (.), or uncertain (?) in image row and column order."""
    smooth = cv2.GaussianBlur(image, (3, 3), 0).astype(np.float32)
    blue, green, red = cv2.split(smooth)
    light = blue + green + red
    warmth = (red - blue) / np.maximum(light, 1)

    board = []
    for row in range(3):
        cells = []
        for column in range(3):
            region = np.s_[
                _cell_slice(row), _cell_slice(column),
            ]
            cells.append(_read_cell(warmth[region], light[region]))
        board.append(cells)
    return board


def _cell_slice(index):
    before = DIVIDER_MARGIN if index > 0 else OUTER_MARGIN
    after = DIVIDER_MARGIN if index < 2 else OUTER_MARGIN
    return slice(index * CELL_SIZE + before, (index + 1) * CELL_SIZE - after)


def _read_cell(warmth, light):
    # Estimate the wood color from the warmer pixels in the cell. All piece
    # colors, including white, are cooler than the bare wood around them.
    wood = np.percentile(warmth, 75)
    threshold = wood - max(0.028, wood * 0.45)
    distinct = light > 48
    if wood < 0.17:
        # In glare, a white piece can be as warm as the wood. Use a local
        # brightness check while keeping cooler pieces visible in shadows.
        wood_light = np.percentile(light[warmth >= threshold], 75)
        distinct &= (warmth < 0.018) | (light > wood_light * 1.05)
    readings = []
    for limit in (threshold, threshold - 0.025, threshold + 0.025):
        mask = ((warmth < limit) & distinct).astype(np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, OPEN_KERNEL)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, CLOSE_KERNEL)
        label = classify_cell(mask)
        if label in ("X", "O"):
            return label
        readings.append(label)
    return readings[0]

def load_image(image_path):
    """Read a saved image as BGR, including HEIC files named with a .jpg extension."""
    path = Path(image_path).resolve()
    try:
        data = path.read_bytes()
    except OSError as error:
        raise RuntimeError(f"Could not read image {path}: {error.strerror}") from error

    if data:
        frame = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is not None:
            return frame

    # HEIC files store their format in a file-type box near the start.
    if data[4:8] == b"ftyp" and data[8:12] in (b"heic", b"heix", b"hevc", b"hevx", b"mif1", b"msf1"):
        try:
            from PIL import Image, ImageOps
            from pillow_heif import register_heif_opener
        except ImportError as error:
            raise RuntimeError(
                f"{path} is a HEIF image. Install its decoder with "
                "python3 -m pip install pillow-heif, or export the image as JPEG."
            ) from error

        register_heif_opener()
        try:
            with Image.open(BytesIO(data)) as image:
                rgb = np.asarray(ImageOps.exif_transpose(image).convert("RGB"))
                return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        except OSError as error:
            raise RuntimeError(f"Could not decode HEIF image {path}: {error}") from error

    raise RuntimeError(f"Could not decode image {path}. Check its file format and contents.")


class GridTracker:
    """Track tape centers near the last grid and hold it through brief occlusion."""

    def __init__(self):
        self.crossings = None
        self.last_seen = float("-inf")
        self.last_search = float("-inf")

    def update(self, frame, now):
        """Return whether the current frame contains a fresh grid measurement."""
        if self.crossings is not None:
            measured = _align_grid(frame, self.crossings)
            if measured is not None:
                self.crossings += 0.50 * (measured - self.crossings)
                self.last_seen = now
                return True
            if now - self.last_seen > GRID_HOLD_SECONDS:
                self.crossings = None
            return False

        if now - self.last_search >= SEARCH_INTERVAL:
            self.last_search = now
            self.crossings = _locate_grid(frame)
            if self.crossings is not None:
                self.last_seen = now
                return True
        return False


class CellConsensus:
    """Confirm changes independently, keeping readings through brief uncertainty."""

    def __init__(self):
        self.recent = deque(maxlen=FRAME_WINDOW)
        self.cells = ["?"] * 9
        self.last_supported = [float("-inf")] * 9

    def update(self, reading, now):
        sample = tuple(cell for row in reading for cell in row)
        self.recent.append(sample)
        for index, observed in enumerate(sample):
            if observed != "?":
                if sum(frame[index] == observed for frame in self.recent) >= STABLE_FRAMES:
                    self.cells[index] = observed
                if observed == self.cells[index]:
                    self.last_supported[index] = now
                    continue
            if now - self.last_supported[index] > CELL_HOLD_SECONDS:
                self.cells[index] = "?"
        return tuple(tuple(self.cells[start:start + 3]) for start in (0, 3, 6))


def draw_overlay(frame, to_image, move=None):
    """Draw the grid and project the recommended cell into the original frame."""
    preview = frame.copy()
    thickness = max(2, round(max(frame.shape[:2]) / 500))
    color = (230, 174, 75)
    cv2.polylines(preview, [_project(GRID_BORDER, to_image)], True, color, thickness, cv2.LINE_AA)
    for start, end in _project(GRID_DIVIDERS, to_image):
        cv2.line(preview, start, end, color, thickness, cv2.LINE_AA)
    if move is not None:
        row, column = move
        inset = 12
        left, top = column * CELL_SIZE + inset, row * CELL_SIZE + inset
        right, bottom = left + CELL_SIZE - 2 * inset, top + CELL_SIZE - 2 * inset
        polygon = _project(np.float32([(left, top), (right, top), (right, bottom), (left, bottom)]), to_image)
        highlight = (65, 245, 95)
        x, y, width, height = cv2.boundingRect(polygon)
        x0, y0 = max(0, x), max(0, y)
        region = preview[y0:max(0, y + height), x0:max(0, x + width)]
        if region.size:
            shaded = region.copy()
            cv2.fillConvexPoly(shaded, polygon - np.int32([x0, y0]), highlight, cv2.LINE_AA)
            cv2.addWeighted(shaded, 0.33, region, 0.67, 0, dst=region)
        cv2.polylines(preview, [polygon], True, highlight, thickness + 1, cv2.LINE_AA)
    return preview


def _aim_point(move, to_image, settings):
    """Return the image point the camera must center so the dart hits the square.

    The barrel is above the camera, so the camera aims below the square's
    center by that distance. Working in board centimeters keeps this
    correction right at any distance and viewing angle.
    """
    row, column = move
    x = (column + 0.5) * CELL_SIZE + settings.aim_offset_cm_x * PIXELS_PER_CM
    y = (row + 0.5) * CELL_SIZE + (settings.gun_above_camera_cm + settings.aim_offset_cm_y) * PIXELS_PER_CM
    return cv2.perspectiveTransform(np.float32([[[x, y]]]), to_image)[0, 0]


def _recommend(board, recommend_move, allow_unknown=False):
    """Run the strategy. With allow_unknown, unreadable squares are never played."""
    if recommend_move is None or board is None:
        return None, None
    if any("?" in row for row in board):
        if not allow_unknown:
            return None, None
        board = tuple(tuple(BLOCKED if cell == "?" else cell for cell in row) for row in board)
    try:
        return recommend_move([list(row) for row in board]), None
    except ValueError as error:
        return None, error


def _report_board(board, recommend_move, move, move_error):
    lines = ["Detected board (. = empty, ? = uncertain)", "", "    1 2 3"]
    for number, cells in enumerate(board, start=1):
        lines.append(f"{number} | {' '.join(cells)}")
    if recommend_move is not None:
        if move_error is not None:
            lines.append(f"No recommendation. {move_error}")
        elif move is not None:
            row, column = move
            lines.append(f"Optimal move: square {square_number(move)} (row {row + 1}, column {column + 1})")
        elif any("?" in row for row in board):
            lines.append("Waiting for a clear layout.")
        else:
            lines.append("Game over. No legal move.")
    print("\n".join(lines) + "\n", flush=True)


@dataclass
class Turn:
    """One press of the turn button, from the press until a shot or give-up."""
    pressed_at: float
    board: tuple | None = None
    move: tuple | None = None
    attempts: int = 0
    attempt_active: bool = False


def _advance_turn(turn, mount, board, reading, move, recommend_move, aim_target, settings, turn_log, now):
    """Keep a pressed turn going until one dart is fired or time runs out.

    The press is remembered, so the team never has to press twice (which the
    rules penalize). Returns the turn, or None once it has ended and been logged.
    """
    elapsed = now - turn.pressed_at

    def end(result, seconds_to_fire=None):
        if turn_log is not None:
            turn_log.record(turn.board or board, turn.move, seconds_to_fire, turn.attempts, result)
        return None

    if turn.attempt_active:
        if mount.move is not None:
            if elapsed >= settings.give_up_seconds:
                mount.cancel("Turn time almost up. Stopping without firing.")
            return turn
        # The mount finished this attempt. Decide what happened.
        turn.attempt_active = False
        fire_time = mount.fired_at - turn.pressed_at if mount.fired_at is not None else None
        if mount.result == FIRED:
            return end("FIRED", fire_time)
        if mount.result == UNCONFIRMED:
            # Never press again: a second dart would void the turn.
            return end("PRESS_INTERRUPTED", fire_time)
        if mount.result == TIMEOUT:
            return end("TIMEOUT")
        print("Retrying the shot.", flush=True)

    if elapsed >= settings.give_up_seconds:
        print("Turn time almost up. No shot fired.", flush=True)
        return end("TIMEOUT")

    choice = None
    if board is not None and all("?" not in row for row in board):
        choice = move
    elif board is not None and elapsed >= settings.unknown_fallback_seconds:
        # Some squares stay unreadable (a dart, glare, the referee's arm).
        # Rather than time out, play the best square among those we can read.
        choice, _ = _recommend(board, recommend_move, allow_unknown=True)
        if choice is not None and turn.attempts == 0:
            print("Some squares are unreadable. Playing among the readable ones.", flush=True)
    if choice is None:
        return turn
    row, column = choice
    # Start only when this frame also shows the chosen square as empty.
    if reading is None or reading[row][column] != "." or aim_target(choice) is None:
        return turn
    mount.start(board, choice, now)
    turn.board, turn.move = board, choice
    turn.attempts += 1
    turn.attempt_active = True
    return turn


def detect_board(camera_index=0, image_path=None, recommend_move=None, *, mount=None, settings=None, turn_log=None):
    """Preview the board and let Space accept a layout or start a robot turn."""
    if mount is not None and image_path is not None:
        raise ValueError("A robot turn requires the live camera.")
    settings = settings or Config()

    camera = None
    if image_path is None:
        camera = cv2.VideoCapture(camera_index)
        if not camera.isOpened():
            camera.release()
            raise RuntimeError(f"Could not open camera {camera_index}. Try another --camera index.")
    else:
        frame = load_image(image_path)

    tracker = GridTracker()
    consensus = CellConsensus()
    board = reported = preview = None
    report_at = float("-inf")
    move = move_error = None
    fresh = False
    view = None
    space_armed = True
    last_space_at = float("-inf")
    turn = None
    lockout_until = float("-inf")
    get_key_state = None
    if mount is not None and os_name == "nt":
        from ctypes import windll

        get_key_state = windll.user32.GetAsyncKeyState
    if mount is None:
        print("Press Space to accept the layout or Esc to close the preview.", flush=True)
    else:
        print("Press Space once per turn to play. Esc closes the preview.", flush=True)

    def aim_target(chosen):
        """Aim point for a move in this frame, or None without a fresh in-view grid."""
        if view is None or chosen is None:
            return None
        point = _aim_point(chosen, view, settings)
        height, width = frame.shape[:2]
        return point if 0 <= point[0] < width and 0 <= point[1] < height else None

    try:
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, 960, 720)
        while True:
            if camera is not None or preview is None:
                now = monotonic()
                reading = view = None
                if camera is not None:
                    ok, frame = camera.read()
                    if not ok:
                        # Camera disconnected: log, stop, and let connect_pan_tilt
                        # return the turret to the safe position on the way out.
                        if turn is not None and turn_log is not None:
                            turn_log.record(turn.board or board, turn.move, None, turn.attempts, "CAMERA_LOST")
                        raise RuntimeError("Camera disconnected. Stopping and moving to the safe position.")
                    frame = cv2.rotate(frame, cv2.ROTATE_180)
                    fresh = tracker.update(frame, now)
                    crossings = tracker.crossings
                else:
                    crossings = _locate_grid(frame)
                    fresh = crossings is not None

                if crossings is None:
                    if board is not None:
                        print("Board lost.", flush=True)
                        consensus = CellConsensus()
                        board = reported = None
                        move = move_error = None
                    elif camera is None:
                        print("No board detected in this image.", flush=True)
                    preview = frame
                else:
                    if fresh:
                        grid, to_image = _rectify(frame, crossings)
                        view = to_image
                        reading = tuple(tuple(row) for row in read_board(grid))
                        if camera is None:
                            updated = reading
                        else:
                            updated = consensus.update(reading, now)
                        if updated != board:
                            board = updated
                            move, move_error = _recommend(board, recommend_move)
                    else:
                        to_image = cv2.getPerspectiveTransform(GRID_CROSSINGS, crossings)

                    shown_move = mount.move if mount is not None and mount.move is not None else move
                    preview = draw_overlay(frame, to_image, shown_move)
                    if mount is not None and shown_move is not None:
                        # Red dot: where the camera steers to. It sits below the
                        # square by the barrel height so the dart lands on center.
                        point = _aim_point(shown_move, to_image, settings)
                        if np.all(np.isfinite(point)):
                            cv2.circle(preview, tuple(int(v) for v in np.rint(point)), 5, (40, 40, 230), -1, cv2.LINE_AA)
                    if board != reported:
                        complete = all("?" not in row for row in board)
                        any_known = any(cell != "?" for row in board for cell in row)
                        report_partial = (any_known or reported is not None) and now - report_at >= PARTIAL_REPORT_INTERVAL
                        if complete or report_partial:
                            _report_board(board, recommend_move, move, move_error)
                            reported, report_at = board, now

                if mount is not None:
                    height, width = frame.shape[:2]
                    cv2.drawMarker(preview, (width // 2, height // 2), (255, 255, 255),
                                   cv2.MARKER_CROSS, 16, 2, cv2.LINE_AA)
                    if turn is not None:
                        cv2.putText(preview, f"TURN {now - turn.pressed_at:4.1f}s", (12, 30),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (40, 40, 230), 2, cv2.LINE_AA)
                cv2.imshow(WINDOW, preview)
            key = cv2.waitKey(1 if camera is not None else 25)
            try:
                visible = cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE)
            except cv2.error:
                return None
            if visible < 1 or key == 27:
                return None
            if mount is not None:
                now = monotonic()
                if key == ord(" "):
                    if space_armed:
                        # One press per turn. Extra presses during a turn, or just
                        # after one, are ignored so we never fire on the other team's turn.
                        if turn is not None or mount.move is not None or now < lockout_until:
                            print("Extra button press ignored.", flush=True)
                        else:
                            turn = Turn(pressed_at=now)
                            print("Turn button pressed. Turn started.", flush=True)
                            if mount.at_safe:
                                mount.leave_safe(now)
                    space_armed = False
                    last_space_at = now
                elif get_key_state is not None:
                    space_armed = not (get_key_state(ord(" ")) & 0x8000)
                elif now - last_space_at >= 1:
                    space_armed = True

                if turn is not None:
                    turn = _advance_turn(
                        turn, mount, board, reading, move, recommend_move, aim_target, settings, turn_log, now,
                    )
                    if turn is None:
                        lockout_until = now + settings.press_lockout_seconds
                mount.update(board, aim_target(mount.move), frame.shape, now,
                             grid_visible=crossings is not None, turn_active=turn is not None)
                continue
            if key == ord(" "):
                if fresh and board is not None and all("?" not in row for row in board):
                    if move_error is not None:
                        raise move_error
                    return [list(row) for row in board]
                print("Waiting for a clear layout.", flush=True)
    finally:
        if camera is not None:
            camera.release()
        cv2.destroyAllWindows()

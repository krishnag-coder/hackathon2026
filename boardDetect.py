from itertools import combinations

import cv2
import numpy as np

WINDOW = "Board Debug Overlay"
# The corrected image is 360 x 360 pixels, with nine equal 120 x 120 cells.
CELL_SIZE = 120
BOARD_SIZE = 3 * CELL_SIZE
STABLE_FRAMES = 3

# NOISE_AREA ignores specks. MIN_PIECE_AREA requires a larger shape to label it.
NOISE_AREA = 80
MIN_PIECE_AREA = 200
KERNEL = np.ones((3, 3), dtype=np.uint8)

def exiter():
    print("[DEBUG] Exiting.")
    print("\n------------------------\n")


def classify_cell(mask):
    """Classify a binary cell mask as X, O, '.' (empty), or '?' (uncertain).

    White pixels represent candidate piece material. Use the outline and its
    holes to identify the shape.
    """
    # A contour is the outline of a white region or one of its holes.
    # RETR_CCOMP groups outlines into outer contours and their inner holes.
    # CHAIN_APPROX_SIMPLE keeps the endpoints of straight runs to save space.
    contours, hierarchy = cv2.findContours(
        mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE
    )
    if hierarchy is None:
        return "."

    # Reshape the hierarchy to give one entry per
    # contour. Entry [3] is the parent index. A value of -1 means an outer outline.
    hierarchy = hierarchy.reshape(-1, 4)
    objects = [
        index for index, contour in enumerate(contours)
        if hierarchy[index][3] == -1 and cv2.contourArea(contour) >= NOISE_AREA
    ]
    if not objects:
        return "."
    if len(objects) != 1:
        return "?"

    index = objects[0]
    outline = contours[index]
    area = cv2.contourArea(outline)
    _, _, width, height = cv2.boundingRect(outline)
    if area < MIN_PIECE_AREA or area > 0.75 * mask.size:
        return "?"

    # Require the hole to be a direct child of this outline and larger than
    # 10% of its area so a tiny hole from noise doesn't count.
    # A ring-shaped O has a hole surrounded by its foreground contour.
    if any(
        parent == index and cv2.contourArea(contours[i]) > 0.10 * area
        for i, (_, _, _, parent) in enumerate(hierarchy)
    ):
        return "O"

    # An X has four deep gaps between its arms. A hanging tab can add a fifth.
    # Simplify the outline with a tolerance based on its perimeter. The convex
    # hull is like a rubber band around the shape. returnPoints=False gives
    # indices into the outline, which convexityDefects needs.
    outline = cv2.approxPolyDP(outline, 0.012 * cv2.arcLength(outline, True), True)
    hull = cv2.convexHull(outline, returnPoints=False)
    if len(outline) < 8 or len(hull) < 4:
        return "?"
    defects = cv2.convexityDefects(outline, hull)
    if defects is not None:
        # Each defect describes where the outline dips inward from the hull.
        # OpenCV stores depth in units of 1/256 of a pixel. Count only dips
        # deeper than 22% of the piece's shorter bounding-box dimension.
        min_depth = 0.22 * min(width, height)
        deep_gaps = sum(depth / 256 > min_depth for _, _, _, depth in defects.reshape(-1, 4))
        if deep_gaps in (4, 5):
            return "X"
    return "?"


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


def find_grid(frame):
    """Find the four inner grid crossings in a BGR camera frame.

    Return a square, front-facing image of all nine cells, or None if no
    candidate grid has enough evidence along all four dividers.
    """
    # A smaller image makes the edge and line search cheaper on webcam frames.
    scale = min(1, 640 / max(frame.shape[:2]))
    search = cv2.resize(frame, None, fx=scale, fy=scale) if scale < 1 else frame
    gray = cv2.cvtColor(search, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    short_side = min(gray.shape)
    edges = cv2.Canny(gray, 45, 135)
    lines = cv2.HoughLinesP(
        edges, 1, np.pi / 180, 28,
        minLineLength=max(20, int(short_side * 0.13)),
        maxLineGap=max(6, int(short_side * 0.035)),
    )
    if lines is None:
        return None

    lines = lines.reshape(-1, 4)
    lengths = ((lines[:, 2:] - lines[:, :2]) ** 2).sum(axis=1)
    rows, columns = line_pairs(lines[np.argsort(-lengths)], short_side * 0.055)
    if not rows or not columns:
        return None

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
        (width > short_side * 0.055) & (height > short_side * 0.055)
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
        return None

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
    # Favor candidates with strong coverage even on their weakest divider.
    score = coverage.min(axis=1) + coverage.mean(axis=1)
    best = score.argmax()
    if coverage[best].min() < 0.40:
        return None

    # Map the four interior crossings to the dividers at one and two cell
    # widths. The perspective transform also extends into the outer cells.
    a, b = CELL_SIZE, 2 * CELL_SIZE
    grid_crossings = np.float32([(a, a), (b, a), (b, b), (a, b)])
    transform = cv2.getPerspectiveTransform(np.float32(crossings[best] / scale), grid_crossings)
    return cv2.warpPerspective(frame, transform, (BOARD_SIZE, BOARD_SIZE))


def read_board(image):
    """Return a 3 by 3 list of labels from a rectified BGR board image.

    Rows and columns follow the image from top to bottom and left to right.
    A question mark means a cell could not be classified confidently.
    """
    # HSV separates hue (color), saturation (color strength), and value
    # (brightness). Use the same mask for both piece colors. The hue range
    # skips the wood, and the brightness floor helps exclude the dark tape.
    hsv = cv2.cvtColor(cv2.GaussianBlur(image, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (32, 75, 115), (139, 255, 255))
    # Opening removes tiny specks. Closing reconnects small breaks.
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)

    board = []
    for row in range(3):
        cells = []
        for column in range(3):
            # NumPy slices use [y, x] (row, column).
            top, left = row * CELL_SIZE, column * CELL_SIZE
            cell = mask[top:top + CELL_SIZE, left:left + CELL_SIZE]
            cells.append(classify_cell(cell))
        board.append(cells)
    return board


def detect_board(camera_index=0, image_path=None):
    """Detect and preview a tic-tac-toe board from a webcam or saved image.

    Open the webcam at camera_index, or read image_path when one is provided.
    Process each frame automatically and show the camera image until a grid
    is found. Then show the straightened board with a green border and blue
    dividers. Draw on a copy so the overlay never affects recognition.

    find_grid locates possible divider lines and straightens the most
    plausible grid into a square image. It uses line_pairs to group likely
    horizontal and vertical dividers before checking their intersections.
    read_board separates piece pixels from the wood and tape, splits the
    image into nine cells, and calls classify_cell on each cell. That
    function uses contours to distinguish the hole in an O from the gaps
    between the arms of an X, or marks the cell empty or uncertain.

    Report detection changes and stable layouts in the terminal. Accept
    Space once the same layout has appeared for STABLE_FRAMES consecutive
    frames and all cells are known. Return the 3 by 3 list of X, O, and '.'
    labels, or None if the preview closes before acceptance. Raise
    RuntimeError if the source cannot be opened or read. Release the camera
    and close the preview when the function exits.
    """
    camera = None
    if image_path is None:
        camera = cv2.VideoCapture(camera_index)
        if not camera.isOpened():
            camera.release()
            raise RuntimeError(f"Could not open camera {camera_index}. Try another --camera index.")
    else:
        frame = cv2.imread(image_path)
        if frame is None:
            raise RuntimeError(f"Could not read image: {image_path}")

    previous_board = None
    stable_count = 0
    was_detected = False
    print("[DEBUG] Looking for the grid. Press Space in the preview to accept a clear layout.",
          flush=True)

    try:
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, 800, 600)
        while True:
            if camera is not None:
                ok, frame = camera.read()
                if not ok:
                    raise RuntimeError("Could not read an image from the webcam.")
            grid = find_grid(frame)
            if grid is None:
                if was_detected:
                    print("[DEBUG] Board lost.", flush=True)
                preview = frame
                board = None
                stable_count = 0
                ready = False
            else:

                if not was_detected:
                    print("[DEBUG] Board detected.", flush=True)

                # Draw on a copy so the overlay colors never enter the detector.
                preview = grid.copy()
                edge = BOARD_SIZE - 1

                # OpenCV uses BGR colors. The rectified dividers sit at thirds.
                for offset in (CELL_SIZE, 2 * CELL_SIZE):
                    cv2.line(preview, (offset, 0), (offset, edge), (255, 0, 0), 2)
                    cv2.line(preview, (0, offset), (edge, offset), (255, 0, 0), 2)
                cv2.rectangle(preview, (0, 0), (edge, edge), (0, 255, 0), 3)
                board = read_board(grid)
                stable_count = stable_count + 1 if board == previous_board else 1

                # Log once when the labels first reach the stability threshold.
                if stable_count == STABLE_FRAMES:
                    layout = "\n".join(" ".join(row) for row in board)
                    print(f"[DEBUG] Board layout (. = empty, ? = uncertain)\n\n{layout}\n", flush=True)

                ready = stable_count >= STABLE_FRAMES and all("?" not in row for row in board)

            previous_board = board
            was_detected = grid is not None

            # Keep text in the terminal. waitKey also pumps
            # the window's refresh and close events while the terminal logs.

            cv2.imshow(WINDOW, preview)
            key = cv2.waitKey(20)
            try:
                if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    exiter()
                    return None
                
            except cv2.error:
                exiter()
                return None
            
            if key == ord(" "):
                if ready:
                    return board
                print("[DEBUG] Waiting for a clear, steady layout.", flush=True)

    except KeyboardInterrupt:
        exiter()


    finally:
        if camera is not None:
            camera.release()
        cv2.destroyAllWindows()

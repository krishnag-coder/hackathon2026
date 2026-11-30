from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass
from time import monotonic, sleep

BAUD_RATE = 115200
# The Nano sketch must report this version. Older sketches lack SAFE and HOME.
FIRMWARE_READY = b"PAN_TILT_READY 5"
OLD_FIRMWARE = (b"PAN_TILT_READY", b"PAN_TILT_READY 2", b"PAN_TILT_READY 3", b"PAN_TILT_READY 4")
STEP_INTERVAL_SECONDS = 0.25
CENTER_SETTLE_SECONDS = 0.25
HOME_SETTLE_SECONDS = 0.5
CENTER_FRAMES = 3
AIM_TIMEOUT_SECONDS = 24
PRESS_TIMEOUT_SECONDS = 5
SAFE_REPLY_SECONDS = 1.5
PRESS_ALIGNMENT_MARGIN = 0.035
PRESS_LOSS_SECONDS = 0.18
POST_PRESS_SETTLE_SECONDS = 0.9
DEADBAND = 0.015
MAX_STEP = 3
MIN_TICKS, CENTER_TICKS, MAX_TICKS = 287, 307, 327
SEARCH_DELAY_SECONDS = 0.6
FEEDBACK_TIMEOUT_SECONDS = 0.65
RECOVERY_SECONDS = 1.5
SEARCH_POSES = (
    (CENTER_TICKS, CENTER_TICKS), (CENTER_TICKS, MIN_TICKS),
    (MIN_TICKS, MIN_TICKS), (MIN_TICKS, CENTER_TICKS), (MIN_TICKS, MAX_TICKS),
    (CENTER_TICKS, MAX_TICKS), (MAX_TICKS, MAX_TICKS), (MAX_TICKS, CENTER_TICKS),
    (MAX_TICKS, MIN_TICKS), (CENTER_TICKS, CENTER_TICKS),
)

# Results of one aiming attempt, read by the turn logic in boardDetect.py.
FIRED = "fired"              # The press-and-retract cycle completed.
UNCONFIRMED = "unconfirmed"  # A press started but was interrupted. Never retried,
                             # because a second dart would void the turn.
RETRY = "retry"              # Cancelled before any press. Safe to try again.
TIMEOUT = "timeout"          # Stopped because the turn clock is nearly out.


@dataclass
class AimStep:
    axis: int
    previous_position: tuple[int, int]
    previous_error: float
    deadline: float


def _read_position(reply):
    parts = reply.split()
    if len(parts) != 3 or parts[0] != b"POS":
        raise RuntimeError(f"The Nano did not report a mount position ({reply!r}).")
    try:
        pan, tilt = (int(value) for value in parts[1:])
    except ValueError as error:
        raise RuntimeError(f"The Nano reported an invalid mount position ({reply!r}).") from error
    if not (MIN_TICKS <= pan <= MAX_TICKS and MIN_TICKS <= tilt <= MAX_TICKS):
        raise RuntimeError(f"The mount position is outside its travel limits ({pan}, {tilt}).")
    return pan, tilt


class PanTilt:
    """Execute one selected move by aiming, pressing and waiting for retraction."""

    def __init__(self, connection, invert_pan=False, invert_tilt=False, invert_press=False,
                 safe_pose=(CENTER_TICKS, MIN_TICKS)):
        self.connection = connection
        # Unknown until the mount leaves the safe pose with HOME.
        self.position = None
        self.safe_pose = safe_pose
        self.at_safe = False
        self.directions = [-1 if invert_pan else 1, 1 if invert_tilt else -1]
        self.press_command = b"PRESS -\n" if invert_press else b"PRESS +\n"
        self.move = None
        self.board = None
        self.result = None
        self.fired_at = None
        self.aim_deadline = 0.0
        self.press_deadline = None
        self.press_unstable_since = None
        self.press_abort_sent = False
        self.awaiting_board_after_press = False
        self.next_step = 0.0
        self.centered_since = None
        self.centered_frames = 0
        self.feedback = None
        self.recovery_until = None
        self.aim_paused_at = None
        self.blocked_step = None
        self.retried_axes = set()
        self.missing_since = None
        self.search = None

    def go_safe(self):
        """Retract the trigger and point the turret at the floor (safety rule 5)."""
        pan, tilt = self.safe_pose
        self.connection.reset_input_buffer()
        self.connection.write(f"SAFE {pan} {tilt}\n".encode("ascii"))
        deadline = monotonic() + SAFE_REPLY_SECONDS
        while monotonic() < deadline:
            reply = self.connection.readline().strip()
            if reply == b"SAFE_OK":
                break
            if reply.startswith((b"DRIVER_ERROR", b"BAD_COMMAND")):
                self._unexpected_reply(reply, "move to the safe position")
        else:
            raise RuntimeError("The Nano did not confirm the safe position.")
        self.move = self.board = None
        self.press_deadline = None
        self.awaiting_board_after_press = False
        self.feedback = self.recovery_until = None
        self.search = self.missing_since = None
        self.position = None
        self.at_safe = True
        print("Turret in the safe position.", flush=True)

    def leave_safe(self, now):
        """Return to the center of the aiming range when a turn starts."""
        self.connection.write(b"HOME\n")
        self.position = _read_position(self.connection.readline().strip())
        self.at_safe = False
        self.missing_since = self.search = None
        self.next_step = now + HOME_SETTLE_SECONDS

    def start(self, board, move, now):
        if self.move is not None:
            return
        self.board = board
        self.move = move
        self.result = None
        self.fired_at = None
        self.aim_deadline = now + AIM_TIMEOUT_SECONDS
        self.next_step = max(self.next_step, now)
        self.feedback = self.recovery_until = None
        self.aim_paused_at = self.blocked_step = None
        self.retried_axes.clear()
        self._reset_center()
        row, column = move
        print(f"Aiming at square {row * 3 + column + 1} (row {row + 1}, column {column + 1}).", flush=True)

    def cancel(self, message):
        """Stop aiming for the turn clock. A press in progress is left to finish."""
        if self.move is None or self.press_deadline is not None:
            return False
        self._finish(message, UNCONFIRMED if self.awaiting_board_after_press else TIMEOUT)
        return True

    def _reset_center(self):
        self.centered_since = None
        self.centered_frames = 0

    def _finish(self, message, result):
        self.move = None
        self.board = None
        self.result = result
        self.press_deadline = None
        self.awaiting_board_after_press = False
        self.feedback = self.recovery_until = None
        print(message, flush=True)

    def _move_toward(self, destination, now):
        pan, tilt = (
            max(-MAX_STEP, min(MAX_STEP, target - current))
            for target, current in zip(destination, self.position)
        )
        if pan or tilt:
            self.connection.write(f"STEP {pan} {tilt}\n".encode("ascii"))
            self.position = _read_position(self.connection.readline().strip())
            self.next_step = now + STEP_INTERVAL_SECONDS

    def _search_for_board(self, grid_visible, now):
        if grid_visible:
            self.missing_since = self.search = None
            return
        if self.missing_since is None:
            self.missing_since = now
        if now < max(self.next_step, self.missing_since + SEARCH_DELAY_SECONDS):
            return
        if self.search is None:
            self.search = deque(SEARCH_POSES)
            print("Searching for the board within the mount's travel limits.", flush=True)
        while self.search and self.position == self.search[0]:
            self.search.popleft()
            if not self.search:
                print("No board found within the mount's travel limits. Waiting for it to return.", flush=True)
                return
        if self.search:
            self._move_toward(self.search[0], now)

    def _restore_view(self, now):
        step = self.feedback
        self._move_toward(step.previous_position, now)
        self.feedback = None
        self.recovery_until = now + RECOVERY_SECONDS
        if step.axis in self.retried_axes:
            self.blocked_step = step
        else:
            self.retried_axes.add(step.axis)
            self.directions[step.axis] *= -1
        print("Restored the previous camera position. Reacquiring the board.", flush=True)

    def _update_press(self, target, frame_shape, now):
        if self.connection.in_waiting:
            reply = self.connection.readline().strip()
            if reply in (b"PRESS_DONE", b"PRESS_CANCELLED"):
                self.next_step = now + POST_PRESS_SETTLE_SECONDS
                self.missing_since = None
                if reply == b"PRESS_DONE":
                    self._finish("Turn complete. Press-and-retract cycle finished.", FIRED)
                else:
                    self.press_deadline = None
                    self.awaiting_board_after_press = True
                    print("Actuator retracted. Waiting to see the board again.", flush=True)
                return
            self._unexpected_reply(reply, "confirm actuator retraction")
        if now >= self.press_deadline:
            raise RuntimeError("The Nano did not confirm actuator retraction.")
        if self.press_abort_sent:
            return

        height, width = frame_shape[:2]
        aligned = target is not None and (
            abs(target[0] - (width - 1) / 2) <= width * PRESS_ALIGNMENT_MARGIN
            and abs(target[1] - (height - 1) / 2) <= height * PRESS_ALIGNMENT_MARGIN
        )
        if aligned:
            self.press_unstable_since = None
        elif self.press_unstable_since is None:
            self.press_unstable_since = now
        elif now - self.press_unstable_since >= PRESS_LOSS_SECONDS:
            self.connection.write(b"ABORT_PRESS\n")
            self.press_abort_sent = True
            print("Square lost alignment. Retracting the actuator.", flush=True)

    def update(self, board, target, frame_shape, now, *, grid_visible, turn_active):
        """Advance aiming by one frame.

        target is the camera aim point for the chosen square in image pixels:
        the square's center, shifted to correct for the barrel sitting above
        the camera. The mount turns until that point is under the crosshair.
        """
        if self.move is None:
            # Only move during a turn. Between turns the mount stays still,
            # and before the first turn it stays in the safe pose.
            if turn_active and not self.at_safe:
                self._search_for_board(grid_visible, now)
            return
        if self.press_deadline is not None:
            self._update_press(target, frame_shape, now)
            return
        if self.awaiting_board_after_press:
            self._search_for_board(grid_visible, now)
            if now >= self.next_step and board is not None and all("?" not in row for row in board):
                self._finish("Board reacquired after retraction. Button contact was not confirmed.", UNCONFIRMED)
            return

        # Only the chosen square matters. Noise in other squares must not stall the shot.
        row, column = self.move
        cell = board[row][column] if board is not None else "?"
        if cell in ("X", "O"):
            self._finish("Turn cancelled because the target square is taken.", RETRY)
            return
        if cell != "." or target is None:
            self._reset_center()
            if self.aim_paused_at is None:
                self.aim_paused_at = now
            if self.feedback is not None and (not grid_visible or now >= self.feedback.deadline):
                self._restore_view(now)
            elif self.feedback is None and (
                self.recovery_until is None or now >= self.recovery_until
            ):
                self._search_for_board(grid_visible, now)
            return
        self._search_for_board(True, now)
        if self.aim_paused_at is not None:
            self.aim_deadline += now - self.aim_paused_at
            self.aim_paused_at = None
        if now < self.next_step:
            return

        height, width = frame_shape[:2]
        errors = ((target[0] - (width - 1) / 2) / width, (target[1] - (height - 1) / 2) / height)
        if self.feedback is not None:
            step = self.feedback
            delta = errors[step.axis] - step.previous_error
            if abs(delta) >= 0.002:
                ticks = self.position[step.axis] - step.previous_position[step.axis]
                direction = -1 if delta * ticks > 0 else 1
                if direction != self.directions[step.axis]:
                    print(f"Corrected the {('pan', 'tilt')[step.axis]} direction from the camera feedback.", flush=True)
                    self.directions[step.axis] = direction
            self.feedback = None
        self.recovery_until = None

        axis = 0 if abs(errors[0]) >= abs(errors[1]) else 1
        error = errors[axis]
        if self.blocked_step is not None:
            blocked = self.blocked_step
            if abs(error) > DEADBAND and axis == blocked.axis and abs(error - blocked.previous_error) < DEADBAND:
                self.aim_deadline = now + AIM_TIMEOUT_SECONDS
                return
            self.blocked_step = None
        if now >= self.aim_deadline:
            self._finish("Aiming attempt timed out. Trying again.", RETRY)
            return
        if abs(error) <= DEADBAND:
            if self.centered_since is None:
                self.centered_since = now
            self.centered_frames += 1
            if self.centered_frames >= CENTER_FRAMES and now - self.centered_since >= CENTER_SETTLE_SECONDS:
                self.connection.write(self.press_command)
                reply = self.connection.readline().strip()
                if reply != b"PRESS_STARTED":
                    self._unexpected_reply(reply, "confirm the button press started")
                self.fired_at = now
                self.press_deadline = now + PRESS_TIMEOUT_SECONDS
                self.press_unstable_since = None
                self.press_abort_sent = False
                print("Square centered. Firing.", flush=True)
            return

        self._reset_center()
        previous = self.position
        destination = list(previous)
        destination[axis] += self.directions[axis] * (1 if error > 0 else -1)
        self._move_toward(destination, now)
        if self.position != previous:
            self.feedback = AimStep(axis, previous, error, now + FEEDBACK_TIMEOUT_SECONDS)
        elif axis not in self.retried_axes:
            self.retried_axes.add(axis)
            self.directions[axis] *= -1
        else:
            self._finish("The mount reached its travel limit. Trying again.", RETRY)

    @staticmethod
    def _unexpected_reply(reply, operation):
        detail = reply.decode("ascii", errors="replace") or "no acknowledgement"
        raise RuntimeError(f"Could not {operation} ({detail}).")


@contextmanager
def connect_pan_tilt(port, invert_pan=False, invert_tilt=False, invert_press=False,
                     safe_pose=(CENTER_TICKS, MIN_TICKS)):
    """Connect to the Nano, move to the safe pose, and return there on any exit.

    The finally block runs on Esc, errors (including camera disconnection)
    and Ctrl+C, so the turret always ends pointing at the floor.
    """
    try:
        import serial
    except ImportError as error:
        raise RuntimeError("Camera aiming requires pyserial. Install it with python -m pip install pyserial.") from error

    try:
        connection = serial.Serial(baudrate=BAUD_RATE, timeout=0.12, write_timeout=0.12)
        connection.port = port
        connection.dtr = False
        connection.rts = False
        with connection:
            deadline = monotonic() + 4
            while monotonic() < deadline:
                connection.write(b"?\n")
                reply = connection.readline().strip()
                if reply in (b"PRESS_DONE", b"PRESS_CANCELLED"):
                    # A previous preview can close while the Nano retracts.
                    # Consume the reply to this query before sending another.
                    reply = connection.readline().strip()
                if reply == FIRMWARE_READY:
                    mount = PanTilt(connection, invert_pan, invert_tilt, invert_press, safe_pose)
                    mount.go_safe()
                    try:
                        yield mount
                    finally:
                        try:
                            mount.go_safe()
                        except (RuntimeError, serial.SerialException) as error:
                            print(f"WARNING: could not reach the safe position ({error}). Use the emergency stop.")
                    return
                if reply in OLD_FIRMWARE:
                    raise RuntimeError("Upload the updated panTilt.ino (version 5 adds the safe position).")
                if reply.startswith(b"DRIVER_ERROR"):
                    detail = reply.partition(b" ")[2].decode("ascii", errors="replace")
                    raise RuntimeError(detail + "." if detail else "The Nano could not reach its PCA9685 servo driver.")
                if reply.startswith(b"PRESS_ERROR"):
                    PanTilt._unexpected_reply(reply, "confirm the previous press cycle")
                if reply == b"BUSY":
                    sleep(0.1)
    except serial.SerialException as error:
        raise RuntimeError(f"Could not communicate with the camera mount on {port}: {error}") from error

    raise RuntimeError(f"No camera-mount reply on {port}. Close Serial Monitor and load panTilt.ino on the Nano.")

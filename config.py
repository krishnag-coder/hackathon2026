"""Load config.json, the only file the rules allow us to edit during calibration.

Every setting has a safe default here. config.json only needs the keys you
want to change. Keys starting with "_" are treated as comments.
"""
import json
from dataclasses import dataclass, fields
from pathlib import Path

DEFAULT_PATH = Path(__file__).with_name("config.json")
# Hard limits for the safe pose. They must match SAFE_LIMIT_MIN/MAX in panTilt.ino.
SAFE_LIMITS = (205, 410)


@dataclass
class Config:
    # Our side for this game: "X" or "O". Required for robot turns, because
    # the turn order cannot be inferred from the board once a shot misses.
    turn: str | None = None
    camera: int = 1
    # The barrel sits this far above the camera lens. The camera aims this
    # far below the square's center so the dart lands on the center.
    gun_above_camera_cm: float = 10.2
    # Fine adjustment from test shots, in cm on the board.
    # +x moves the hit to the right, +y moves the hit down.
    aim_offset_cm_x: float = 0.0
    aim_offset_cm_y: float = 0.0
    # Servo ticks for the safe pose (pointing at the floor in front of the
    # board). CALIBRATE: check which tilt direction points down on your mount.
    safe_pan: int = 307
    safe_tilt: int = 287
    invert_pan: bool = False
    invert_tilt: bool = False
    invert_press: bool = False
    # Stop trying to fire this long after the turn button (turn limit is 60 s).
    give_up_seconds: float = 55.0
    # After this long, treat unreadable (?) squares as taken and play anyway.
    unknown_fallback_seconds: float = 15.0
    # Ignore the turn button this long after a turn ends, so an accidental
    # double press cannot fire on the other team's turn.
    press_lockout_seconds: float = 5.0
    log_dir: str = "logs"


def load_config(path=None):
    """Read the config file and return a validated Config."""
    path = Path(path) if path else DEFAULT_PATH
    if not path.exists():
        if path == DEFAULT_PATH:
            return Config()
        raise RuntimeError(f"Config file {path} does not exist.")
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise RuntimeError(f"Could not read config file {path}: {error}") from error

    known = {field.name for field in fields(Config)}
    unknown = sorted(key for key in data if key not in known and not key.startswith("_"))
    if unknown:
        raise RuntimeError(f"Unknown keys in {path.name}: {', '.join(unknown)}")
    config = Config(**{key: value for key, value in data.items() if key in known})

    if config.turn is not None:
        config.turn = str(config.turn).upper()
        if config.turn not in ("X", "O"):
            raise RuntimeError('"turn" in the config must be "X" or "O".')
    for name in ("safe_pan", "safe_tilt"):
        value = getattr(config, name)
        if not SAFE_LIMITS[0] <= value <= SAFE_LIMITS[1]:
            raise RuntimeError(f'"{name}" must be between {SAFE_LIMITS[0]} and {SAFE_LIMITS[1]} ticks.')
    return config

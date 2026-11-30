"""Write one CSV row per turn: board seen, move chosen and time to fire."""
import csv
from datetime import datetime
from pathlib import Path

FIELDS = (
    "logged_at", "player", "board_seen", "move_square", "move_row", "move_col",
    "seconds_to_fire", "attempts", "result",
)


def square_number(move):
    """Convert a zero-based (row, column) to the arena's square number 1-9."""
    row, column = move
    return row * 3 + column + 1


class TurnLog:
    def __init__(self, directory, player):
        directory = Path(directory)
        if not directory.is_absolute():
            directory = Path(__file__).parent / directory
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / f"turns-{datetime.now():%Y%m%d}.csv"
        self.player = player

    def record(self, board, move, seconds_to_fire, attempts, result):
        """Append one turn. board rows are written as XO./ text, e.g. X.O/.X./..O."""
        row = {
            "logged_at": datetime.now().isoformat(timespec="seconds"),
            "player": self.player,
            "board_seen": "/".join("".join(cells) for cells in board) if board else "",
            "move_square": square_number(move) if move else "",
            "move_row": move[0] + 1 if move else "",
            "move_col": move[1] + 1 if move else "",
            "seconds_to_fire": f"{seconds_to_fire:.2f}" if seconds_to_fire is not None else "",
            "attempts": attempts,
            "result": result,
        }
        new_file = not self.path.exists()
        with self.path.open("a", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, fieldnames=FIELDS)
            if new_file:
                writer.writeheader()
            writer.writerow(row)
        print(
            f"[TURN LOG] {result}: board {row['board_seen'] or '?'}, square {row['move_square'] or '-'}, "
            f"time to fire {row['seconds_to_fire'] or '-'} s",
            flush=True,
        )

from functools import lru_cache

EMPTY = "."
# A square the camera could not read. It is never played and counts for nobody.
BLOCKED = "#"
# The 3 x 3 board is flattened left to right, top to bottom. These index
# triples represent the three rows, three columns, and two diagonals.
WINNING_LINES = (
    (0, 1, 2), (3, 4, 5), (6, 7, 8),
    (0, 3, 6), (1, 4, 7), (2, 5, 8),
    (0, 4, 8), (2, 4, 6),
)
# Prefer the center, then corners, when moves have the same score.
MOVE_ORDER = (4, 0, 2, 6, 8, 1, 3, 5, 7)


def has_won(cells, player):
    """Check whether X or O fills any winning line in the flat board tuple."""
    return any(all(cells[index] == player for index in line) for line in WINNING_LINES)


# Different move orders can lead to the same board and player. Cache that score
# so the search explores that position only once.
@lru_cache(maxsize=None)
def minimax(cells, player):
    """Score the position assuming both players play their best moves.

    The player argument is the side to move. Positive scores favor X, negative
    scores favor O, and zero is a draw. Larger magnitudes mean earlier wins.
    """
    remaining = cells.count(EMPTY)
    # Positive scores favor X, and negative scores favor O. A win with more
    # empty cells happened sooner, so it gets a larger absolute score.
    if has_won(cells, "X"):
        return remaining + 1
    if has_won(cells, "O"):
        return -(remaining + 1)
    if remaining == 0:
        return 0

    next_player = "O" if player == "X" else "X"
    scores = []
    for index in MOVE_ORDER:
        if cells[index] == EMPTY:
            # Replace this cell in a new tuple so each branch has its own board.
            next_board = cells[:index] + (player,) + cells[index + 1:]
            scores.append(minimax(next_board, next_player))

    # Each player assumes the other will choose the best score for their side.
    return max(scores) if player == "X" else min(scores)


def find_best_move(board, *, player=None):
    """Return the best move as a zero-based (row, column) pair.

    Infer the turn under standard X-first rules, or analyze a setup with an
    explicit player. Return None for a finished game.
    """
    if len(board) != 3 or any(len(row) != 3 for row in board):
        raise ValueError("Expected a 3 by 3 board.")

    cells = tuple(cell for row in board for cell in row)
    if any(cell not in (EMPTY, BLOCKED, "X", "O") for cell in cells):
        raise ValueError("Board cells must be X, O, '#' for unreadable, or '.' for empty.")

    x_won, o_won = has_won(cells, "X"), has_won(cells, "O")
    if player is None:
        x_count, o_count = cells.count("X"), cells.count("O")
        if (
            x_count - o_count not in (0, 1)
            or (x_won and (o_won or x_count != o_count + 1))
            or (o_won and x_count != o_count)
        ):
            raise ValueError("The board is invalid under X-first rules. Use --turn X or --turn O for a staged layout.")
        player = "X" if x_count == o_count else "O"
    elif player not in ("X", "O"):
        raise ValueError("The player must be X or O.")
    elif x_won and o_won:
        raise ValueError("The detected board has two winners.")

    if x_won or o_won or EMPTY not in cells:
        return None

    next_player = "O" if player == "X" else "X"
    scores_by_move = {}
    for index in MOVE_ORDER:
        if cells[index] == EMPTY:
            next_board = cells[:index] + (player,) + cells[index + 1:]
            scores_by_move[index] = minimax(next_board, next_player)

    # max/min keep the first move when scores tie. The dictionary preserves MOVE_ORDER.
    choose = max if player == "X" else min
    best_index = choose(scores_by_move, key=scores_by_move.get)
    return divmod(best_index, 3)

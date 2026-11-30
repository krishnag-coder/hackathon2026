import argparse

from boardDetect import detect_board
from minimax import find_best_move


def main():
    """Read CLI options, accept a detected board, and print the recommended move.

    Return 0 for a completed or cancelled run and 1 for a camera or board error.
    """
    parser = argparse.ArgumentParser(description="Read a tic-tac-toe board and suggest a move.")
    parser.add_argument("--camera", type=int, default=1, help="Webcam Index 1 (Non default USB webcam used)")
    parser.add_argument("--image", help="Debug detection from a saved image instead of a webcam")
    args = parser.parse_args()

    try:

        board = detect_board(args.camera, args.image)
        # Closing the preview before accepting a reading returns None.
        if board is None:
            return 0
        
        print("Detected board:")
        for row in board:
            print(" ".join(row))

        move = find_best_move(board)
    except (RuntimeError, ValueError) as error:
        print(error)
        return 1

    if move is None:
        print("Game over. No legal move.")
    else:
        row, column = move
        # Convert zero-based Python indices to row and column numbers 1 through 3.
        print(f"Optimal move: row {row + 1}, column {column + 1}")
    return 0


if __name__ == "__main__":

    print("\n------------------------\n")
    raise SystemExit(main())
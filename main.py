import argparse
from functools import partial

import cv2

from boardDetect import detect_board, exiter
from minimax import find_best_move
from nanoStatus import check_nano_status


def main():
    """Preview a tic-tac-toe board and highlight the optimal move."""
    parser = argparse.ArgumentParser(description="Read a tic-tac-toe board and suggest a move.")
    parser.add_argument("--camera", type=int, default=1, help="Webcam index (default: 1, the USB webcam)")
    parser.add_argument("--image", help="Read a saved image instead of a webcam")
    parser.add_argument("--turn", choices=("X", "O"), help="Choose the player to move in a staged layout")
    parser.add_argument("--nano-status", metavar="PORT", help="Check a USB-only Nano running serialProbe")
    try:
        args = parser.parse_args()
        if args.nano_status:
            check_nano_status(args.nano_status)
            print(f"Nano status OK on {args.nano_status}.")
            return 0

        recommend_move = partial(find_best_move, player=args.turn)
        detect_board(args.camera, args.image, recommend_move=recommend_move)
        return 0
    except (RuntimeError, ValueError, cv2.error) as error:
        print(error)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        # Lower-level functions raise errors and release their own resources.
        # Log the end of the run once, after the error or result is printed.
        exiter()


if __name__ == "__main__":

    print("\n------------------------\n")
    raise SystemExit(main())

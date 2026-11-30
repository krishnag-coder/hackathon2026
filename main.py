import argparse
from functools import partial

import cv2

from boardDetect import detect_board, exiter
from minimax import find_best_move
from nanoStatus import check_nano_status
from panTilt import connect_pan_tilt


def main():
    """Preview a tic-tac-toe board and highlight the optimal move."""
    parser = argparse.ArgumentParser(description="Read a tic-tac-toe board and suggest a move.")
    parser.add_argument("--camera", type=int, default=1, help="Webcam index (default: 1, the USB webcam)")
    parser.add_argument("--image", help="Read a saved image instead of a webcam")
    parser.add_argument("--turn", choices=("X", "O"), help="Choose the player to move in a staged layout")
    hardware = parser.add_mutually_exclusive_group()
    hardware.add_argument("--nano-status", metavar="PORT", help="Check a USB-only Nano running serialProbe")
    hardware.add_argument("--aim-port", metavar="PORT", help="Play the suggested square with the Nano when Space is pressed")
    parser.add_argument("--invert-pan", action="store_true", help="Reverse the left/right servo direction")
    parser.add_argument("--invert-tilt", action="store_true", help="Reverse the up/down servo direction")
    parser.add_argument("--invert-press", action="store_true", help="Reverse the channel 2 button-press stroke")
    try:
        args = parser.parse_args()
        if args.aim_port and args.image:
            parser.error("--aim-port requires the live camera.")
        if (args.invert_pan or args.invert_tilt or args.invert_press) and not args.aim_port:
            parser.error("Servo direction options require --aim-port.")
        if args.nano_status:
            check_nano_status(args.nano_status)
            print(f"Nano status OK on {args.nano_status}.")
            return 0

        recommend_move = partial(find_best_move, player=args.turn)
        if args.aim_port:
            with connect_pan_tilt(args.aim_port, args.invert_pan, args.invert_tilt, args.invert_press) as mount:
                detect_board(args.camera, recommend_move=recommend_move, mount=mount)
        else:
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

import argparse
from functools import partial

import cv2

from boardDetect import detect_board, exiter
from config import load_config
from minimax import find_best_move
from nanoStatus import check_nano_status
from panTilt import connect_pan_tilt
from turnLog import TurnLog


def main():
    """Preview a tic-tac-toe board, or play robot turns with --aim-port."""
    parser = argparse.ArgumentParser(description="Read a tic-tac-toe board and suggest or play a move.")
    parser.add_argument("--config", help="Config file (default: config.json next to this script)")
    parser.add_argument("--camera", type=int, help="Webcam index (overrides config; default 1, the USB webcam)")
    parser.add_argument("--image", help="Read a saved image instead of a webcam")
    parser.add_argument("--turn", choices=("X", "O"), help="Our side this game (overrides config)")
    hardware = parser.add_mutually_exclusive_group()
    hardware.add_argument("--nano-status", metavar="PORT", help="Check a USB-only Nano running serialProbe")
    hardware.add_argument("--aim-port", metavar="PORT", help="Play robot turns with the Nano on this port")
    parser.add_argument("--invert-pan", action="store_true", help="Reverse the left/right servo direction")
    parser.add_argument("--invert-tilt", action="store_true", help="Reverse the up/down servo direction")
    parser.add_argument("--invert-press", action="store_true", help="Reverse the channel 2 trigger stroke")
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

        config = load_config(args.config)
        camera = args.camera if args.camera is not None else config.camera
        player = args.turn or config.turn

        if args.aim_port:
            # The side must be explicit: after a missed shot the X/O counts no
            # longer tell whose turn it is.
            if player is None:
                parser.error('Set our side with --turn X/O or "turn" in config.json.')
            print(f"Playing as {player}. Barrel {config.gun_above_camera_cm} cm above the camera.")
            recommend_move = partial(find_best_move, player=player)
            turn_log = TurnLog(config.log_dir, player)
            print(f"Logging turns to {turn_log.path}")
            with connect_pan_tilt(
                args.aim_port,
                args.invert_pan or config.invert_pan,
                args.invert_tilt or config.invert_tilt,
                args.invert_press or config.invert_press,
                safe_pose=(config.safe_pan, config.safe_tilt),
            ) as mount:
                detect_board(camera, recommend_move=recommend_move, mount=mount,
                             settings=config, turn_log=turn_log)
        else:
            recommend_move = partial(find_best_move, player=player)
            detect_board(camera, args.image, recommend_move=recommend_move, settings=config)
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

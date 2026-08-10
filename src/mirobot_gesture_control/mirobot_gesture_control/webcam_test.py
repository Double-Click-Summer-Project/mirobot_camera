"""Simple standalone webcam connection test."""

from __future__ import annotations

import argparse
from typing import Optional, Sequence


def _positive_int(value: str) -> int:
    parsed = int(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError('value must be greater than zero')
    return parsed


def build_parser() -> argparse.ArgumentParser:
    """Build the standalone webcam test argument parser."""
    parser = argparse.ArgumentParser(
        description='Check a webcam without starting ROS2 or Mirobot control.'
    )
    parser.add_argument('--camera-index', type=int, default=0)
    parser.add_argument('--width', type=_positive_int, default=640)
    parser.add_argument('--height', type=_positive_int, default=480)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Run the webcam preview until the user quits or an error occurs."""
    args = build_parser().parse_args(argv)
    try:
        import cv2
    except ImportError as exc:
        print(f'Error: OpenCV is required ({exc}).')
        return 2

    capture = cv2.VideoCapture(args.camera_index)
    try:
        if not capture.isOpened():
            print(
                f'Error: could not open camera index {args.camera_index}. '
                'Check the index, USB connection, and camera permissions.'
            )
            return 1

        capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        while True:
            ok, frame = capture.read()
            if not ok or frame is None:
                print(
                    'Error: failed to read a frame from camera index '
                    f'{args.camera_index}.'
                )
                return 1
            cv2.imshow('Webcam Test - q/ESC to quit', frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                return 0
    except KeyboardInterrupt:
        return 0
    finally:
        capture.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    raise SystemExit(main())

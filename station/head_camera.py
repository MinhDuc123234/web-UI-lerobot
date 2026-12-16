"""Publish a fixed camera for the read-only 3D table preview (Windows)."""
import argparse
import json
import time
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'ui' / 'data'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', type=int, default=1, help='Windows camera index (default: 1)')
    parser.add_argument('--stream', choices=('head', 'wrist', 'side'), default='head')
    args = parser.parse_args()
    cap = cv2.VideoCapture(args.camera, cv2.CAP_DSHOW)
    if not cap.isOpened():
        raise SystemExit(f'Cannot open camera {args.camera}')
    print(f'{args.stream} camera {args.camera}: read-only preview. Ctrl+C to stop.', flush=True)
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                time.sleep(.2)
                continue
            ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                tmp = DATA / f'{args.stream}-camera.tmp'
                tmp.write_bytes(encoded.tobytes())
                try:
                    tmp.replace(DATA / f'{args.stream}-camera.jpg')
                except PermissionError:
                    # On Windows the server may have the previous JPEG open briefly.
                    # Drop this frame and retry with the next one.
                    time.sleep(.05)
                    continue
                tmp = DATA / f'{args.stream}-camera-state.tmp'
                tmp.write_text(json.dumps({'timestamp_ms': time.time() * 1000, 'camera': args.camera}))
                try:
                    tmp.replace(DATA / f'{args.stream}-camera-state.json')
                except PermissionError:
                    pass  # A concurrent reader can hold the previous state briefly.
            time.sleep(.15)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()


if __name__ == '__main__':
    main()

"""Read one frame from available cameras; no robot commands."""
from pathlib import Path
import cv2

out = Path(__file__).resolve().parents[1] / 'ui' / 'data'
for index in range(5):
    cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
    try:
        if not cap.isOpened():
            print(index, 'unavailable', flush=True)
            continue
        ok, frame = cap.read()
        if not ok:
            print(index, 'no frame', flush=True)
            continue
        path = out / f'camera-probe-{index}.jpg'
        if not cv2.imwrite(str(path), frame):
            raise RuntimeError(f'Could not save {path}')
        print(index, 'frame', frame.shape, str(path), flush=True)
    finally:
        cap.release()

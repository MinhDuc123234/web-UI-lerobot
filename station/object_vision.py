"""Read head-camera snapshots and publish object detections; never commands motors."""
import json
import os
import time
from pathlib import Path
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'ui/data'
os.environ.setdefault('YOLO_CONFIG_DIR', str(ROOT / '.yolo-config'))
from ultralytics import YOLO
from detect_pen import detect_pen


def publish(path, content):
    tmp = path.with_suffix('.tmp')
    tmp.write_bytes(content)
    try:
        tmp.replace(path)
    except PermissionError:
        pass


def main():
    path = ROOT / 'yolo11n.pt'
    if not path.exists():
        raise SystemExit('Missing yolo11n.pt model weights')
    model = YOLO(str(path))
    print('Object vision ready; reading head camera snapshots.', flush=True)
    while True:
        try:
            state = json.loads((DATA / 'head-camera-state.json').read_text())
            if time.time() * 1000 - state['timestamp_ms'] > 2500:
                time.sleep(.5)
                continue
            frame = cv2.imread(str(DATA / 'head-camera.jpg'))
            if frame is None:
                time.sleep(.2)
                continue
            result = model.predict(frame, imgsz=640, conf=.35, verbose=False)[0]
            objects = []
            pen = detect_pen(frame)
            for box in result.boxes:
                coords = [round(float(v)) for v in box.xyxy[0].tolist()]
                x1, y1, x2, y2 = coords
                name, confidence = model.names[int(box.cls[0])], float(box.conf[0])
                objects.append({'name': name, 'confidence': round(confidence, 2), 'box_px': coords, 'source': 'model'})
                cv2.rectangle(frame, (x1, y1), (x2, y2), (50, 220, 80), 2)
                cv2.putText(frame, f'{name} {confidence:.2f}', (x1, max(16, y1-5)), cv2.FONT_HERSHEY_SIMPLEX, .5, (50, 220, 80), 2)
            if pen:
                cv2.polylines(frame, [np.array(pen['box_px'], np.int32)], True, (255, 180, 0), 2)
                objects.append({'name': 'blue pen candidate', 'center_px': pen['center_px'], 'source': 'colour'})
            ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                publish(DATA / 'vision.jpg', encoded.tobytes())
                payload = {'timestamp_ms': time.time()*1000, 'camera_timestamp_ms': state['timestamp_ms'], 'objects': objects}
                publish(DATA / 'vision-state.json', json.dumps(payload).encode())
            time.sleep(.2)
        except (OSError, ValueError, KeyError) as error:
            print(f'Waiting for camera: {error}', flush=True)
            time.sleep(.5)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass

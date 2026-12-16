"""Run the trained halogen detector on browser-provided JPEG frames."""
from __future__ import annotations

import base64
import contextlib
import json
import os
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault('YOLO_CONFIG_DIR', str(ROOT / '.yolo-config'))
WEIGHTS = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / 'models/vision/yolo26s_1024_halogendetect.pt'
CONFIDENCE = 0.50

with contextlib.redirect_stdout(sys.stderr):
    from ultralytics import YOLO
    if not WEIGHTS.is_file():
        raise FileNotFoundError(f'Missing checkpoint: {WEIGHTS}')
    model = YOLO(str(WEIGHTS))
    if model.task not in ('detect', 'segment'):
        raise ValueError('Model phải hỗ trợ nhận diện hoặc phân đoạn')

if len(sys.argv) > 2 and sys.argv[2] == '--validate':
    print(json.dumps({'task': model.task, 'names': model.names}), flush=True)
    sys.exit(0)

for line in sys.stdin:
    try:
        encoded = base64.b64decode(line.strip(), validate=True)
        frame = cv2.imdecode(np.frombuffer(encoded, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise ValueError('Invalid JPEG frame')
        with contextlib.redirect_stdout(sys.stderr):
            result = model.predict(frame, imgsz=1024, conf=CONFIDENCE,
                                   device='cpu', verbose=False, save=False)[0]
        detections = []
        masks = result.masks.xy if result.masks is not None else None
        for index, box in enumerate(result.boxes):
            cls = int(box.cls[0])
            detection = {'name': str(model.names[cls]), 'confidence': float(box.conf[0]),
                         'box': [float(v) for v in box.xyxy[0]]}
            if masks is not None and index < len(masks):
                detection['polygon'] = [[float(x), float(y)] for x, y in masks[index]]
            detections.append(detection)
        output = {'width': frame.shape[1], 'height': frame.shape[0], 'detections': detections}
    except Exception as error:
        output = {'error': str(error)}
    print(json.dumps(output, allow_nan=False), flush=True)

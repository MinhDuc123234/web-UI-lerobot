"""Detect a blue pen in a wrist-camera image without moving the robot.

Run: python station/detect_pen.py --camera 0
The annotated image is written to ui/data/pen-detection.jpg.
This is an image-space preview, not a calibrated grasp position.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def detect_pen(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (90, 60, 35), (135, 255, 255))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        if cv2.contourArea(contour) < 150:
            continue
        bx, by, bw, bh = cv2.boundingRect(contour)
        image_h, image_w = frame.shape[:2]
        if bx <= 1 or by <= 1 or bx + bw >= image_w - 1 or by + bh >= image_h - 1:
            continue
        (x, y), (width, height), angle = cv2.minAreaRect(contour)
        short, long = sorted((width, height))
        if short < 2 or long / short < 2:
            continue
        box = cv2.boxPoints(((x, y), (width, height), angle)).astype(int)
        direction = angle if width >= height else angle + 90
        candidates.append((cv2.contourArea(contour), dict(center_px=[round(x, 1), round(y, 1)],
                          direction_deg=round(direction % 180, 1), length_px=round(long, 1),
                          width_px=round(short, 1), box_px=box.tolist())))
    return max(candidates, key=lambda item: item[0])[1] if candidates else None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--image', type=Path, help='Read an existing image instead of opening a camera')
    parser.add_argument('--output', type=Path, default=ROOT / 'ui/data/pen-detection.jpg')
    args = parser.parse_args()
    if args.image:
        frame = cv2.imread(str(args.image))
    else:
        cap = cv2.VideoCapture(args.camera, cv2.CAP_DSHOW)
        try:
            frame = None
            for _ in range(5):
                ok, candidate = cap.read()
                if ok:
                    frame = candidate
        finally:
            cap.release()
    if frame is None:
        raise SystemExit('Could not read an image from the camera or file.')
    result = detect_pen(frame)
    if result:
        cv2.polylines(frame, [np.array(result['box_px'], np.int32)], True, (0, 255, 0), 2)
        center = tuple(round(v) for v in result['center_px'])
        cv2.drawMarker(frame, center, (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
        cv2.putText(frame, 'Blue pen candidate', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 0), 2)
    else:
        cv2.putText(frame, 'No blue pen detected', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 255), 2)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(args.output), frame):
        raise SystemExit('Could not write output image.')
    print(json.dumps({'detection': result, 'image': str(args.output),
                      'note': 'Image pixels only; not calibrated for robot motion.'}, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()

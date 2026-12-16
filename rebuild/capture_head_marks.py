"""Save manually inspected head-camera mark pixels; never commands hardware."""
import argparse
import json
import time
from pathlib import Path
import cv2
import numpy as np

from rebuild.kinematics import ROOT


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('top-left', 'top-right', 'bottom-left', 'bottom-right'):
        parser.add_argument('--'+name, nargs=2, type=float, required=True, metavar=('X', 'Y'))
    args = parser.parse_args()
    camera = ROOT/'ui/data/head-camera.jpg'
    state = json.loads((ROOT/'ui/data/head-camera-state.json').read_text())
    if abs(time.time()*1000-state['timestamp_ms']) > 2000:
        raise SystemExit('Head camera is not live')
    blob = camera.read_bytes()
    image = cv2.imdecode(np.frombuffer(blob, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise SystemExit('Cannot read head camera frame')
    height, width = image.shape[:2]
    marks = {n:getattr(args, n) for n in ('top_left','top_right','bottom_left','bottom_right')}
    if any(not np.isfinite(p).all() or not (0 <= p[0] < width and 0 <= p[1] < height) for p in marks.values()):
        raise SystemExit('A marker is outside the camera image')
    out = ROOT/'data/user_verification'
    out.mkdir(parents=True, exist_ok=True)
    old = out/'head_marks.json'
    if old.exists():
        (out/f'head_marks_previous_{time.strftime("%Y%m%d_%H%M%S")}.json').write_bytes(old.read_bytes())
    (out/'head_marks.jpg').write_bytes(blob)
    record = {'camera_index':state['camera'], 'camera_timestamp_ms':state['timestamp_ms'],
              'image_size_px':[width,height], 'marks_px':marks,
              'pixel_coordinates_approximate':True, 'dimensions_known':True,
              'camera_pose_known_moved':False, 'mapping_verified':False}
    old.write_text(json.dumps(record, indent=2))
    print('Recorded four approximate image marks; no robot command sent.')


if __name__ == '__main__':
    main()

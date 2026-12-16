"""Record one read-only camera-mark/FK pair for planar workspace registration.

The user supplies the visible pixel of the physical contact point. This does
not move hardware or assert that the nominal unpadded jaw matches the contact.
"""
import argparse
import hashlib
import json
import time
from pathlib import Path

import cv2
import numpy as np
from rebuild.kinematics import ROOT, tool_pose
from rebuild.localize_pen import inspect_marks
from rebuild.table_geometry import pixel_to_base


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pixel', required=True, nargs=2, type=float, metavar=('X','Y'))
    args = parser.parse_args()
    data = ROOT/'ui/data'
    folder = ROOT/'data/user_verification'
    mapping_bytes = (folder/'workspace_calibration.json').read_bytes()
    ws = json.loads(mapping_bytes)
    cal_path = Path.home()/'.cache/huggingface/lerobot/calibration/robots/so_follower/follower_com7.json'
    cal_bytes = cal_path.read_bytes()
    calibration = json.loads(cal_bytes)
    camera = json.loads((data/'head-camera-state.json').read_text())
    joints = json.loads((data/'joint-monitor.json').read_text())
    now = time.time()*1000
    if any(abs(now-v['timestamp_ms']) > 2000 for v in (camera,joints)) or abs(camera['timestamp_ms']-joints['timestamp_ms']) > 1000:
        raise SystemExit('Camera or joint data is not current')
    if ws['camera_pose_known_moved'] or camera['camera'] != ws['camera_index_at_capture']:
        raise SystemExit('Head camera is not the captured calibration camera')
    reference = cv2.imread(str(folder/'head_marks.jpg'))
    image = cv2.imread(str(data/'head-camera.jpg'))
    checks = inspect_marks(reference, image, ws['marked_points_px'])
    if len(checks) != 4 or sum(item['stable'] for item in checks) < 3:
        raise SystemExit('Fewer than three workspace corners can be matched')
    mapping = {'image_to_base_xy':ws['image_to_workspace_xy'], 'image_hull_px':ws['image_hull_px']}
    workspace_xy = pixel_to_base(mapping, args.pixel)
    T = tool_pose(joints['raw_positions'], calibration)
    # The existing repository's fixed-jaw tip estimate, not a pad measurement.
    nominal_tip = T @ np.array([.001, 0., .0063, 1.])
    sample = {'timestamp_ms':now, 'camera_timestamp_ms':camera['timestamp_ms'],
              'joint_timestamp_ms':joints['timestamp_ms'], 'contact_pixel':args.pixel,
              'workspace_xy_m':workspace_xy.tolist(), 'raw_positions':joints['raw_positions'],
              'nominal_jaw_tip_base_m':nominal_tip[:3].tolist(),
              'motor_calibration_sha256':hashlib.sha256(cal_bytes).hexdigest(),
              'workspace_sha256':hashlib.sha256(mapping_bytes).hexdigest(),
              'camera_mark_checks':checks,
              'contact_and_pad_offset_verified':False}
    samples = folder/'registration_samples'
    samples.mkdir(parents=True, exist_ok=True)
    name = str(time.time_ns())
    (samples/(name+'.json')).write_text(json.dumps(sample,indent=2))
    cv2.imwrite(str(samples/(name+'.jpg')), image)
    print(json.dumps({'sample':name, 'workspace_cm':(workspace_xy*100).tolist(),
                      'nominal_jaw_base_mm':(nominal_tip[:3]*1000).tolist(),
                      'verified':False, 'motion_sent':False},indent=2))


if __name__ == '__main__':
    main()

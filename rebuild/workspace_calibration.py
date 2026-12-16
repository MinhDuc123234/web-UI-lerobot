"""Create an experimental image-to-local-table mapping from four manual marks.

The mapping does not identify the robot base and must not be used for motion.
"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
from rebuild.kinematics import ROOT
from rebuild.table_geometry import calibrate_plane

MARK_ORDER = ('top_left', 'top_right', 'bottom_right', 'bottom_left')


def create_workspace(marks, width_cm, height_cm):
    dimensions = np.asarray([width_cm, height_cm], float)
    if not np.isfinite(dimensions).all() or np.any(dimensions <= 0):
        raise ValueError('Workspace dimensions must be positive finite centimetres')
    pixels = [marks['marks_px'][name] for name in MARK_ORDER]
    w, h = dimensions/100
    local_m = [[0, 0], [w, 0], [w, h], [0, h]]
    mapping = calibrate_plane(pixels, local_m)
    return {'kind':'image_to_local_workspace', 'camera_index_at_capture':marks['camera_index'],
            'image_size_px':marks['image_size_px'], 'width_cm':float(width_cm),
            'height_cm':float(height_cm), 'origin':'top-left mark',
            'axes':'x toward top-right mark, y toward bottom-left mark',
            'marked_points_px':dict(marks['marks_px']),
            'image_to_workspace_xy':mapping['image_to_base_xy'],
            'image_hull_px':mapping['image_hull_px'],
            'manual_pixels_approximate':bool(marks.get('pixel_coordinates_approximate', True)),
            'camera_pose_known_moved':bool(marks.get('camera_pose_known_moved', False)),
            'camera_distortion_corrected':False, 'held_out_validation_done':False,
            'robot_base_registration_done':False, 'valid_for_robot_motion':False,
            'timestamp_ms':time.time()*1000}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--width-cm', type=float, required=True)
    parser.add_argument('--height-cm', type=float, required=True)
    args = parser.parse_args()
    folder = ROOT/'data/user_verification'
    marks = json.loads((folder/'head_marks.json').read_text())
    workspace = create_workspace(marks, args.width_cm, args.height_cm)
    (folder/'workspace_calibration.json').write_text(json.dumps(workspace, indent=2))
    print(json.dumps(workspace, indent=2))


if __name__ == '__main__':
    main()

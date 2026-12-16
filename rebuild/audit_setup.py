"""Read-only audit of the active follower calibration, TCP and camera provenance."""
import hashlib
import json
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from rebuild.kinematics import ROOT, tool_pose
from so101_kinematics import JOINTS, degrees_from_raw


def digest(data):
    return hashlib.sha256(data).hexdigest()


def main():
    cal_dir = Path.home()/'.cache/huggingface/lerobot/calibration/robots/so_follower'
    user_bytes = (cal_dir/'follower_com7.json').read_bytes()
    user_cal = json.loads(user_bytes)
    repo_bytes = (ROOT/'calibration/follower.json').read_bytes()
    state = json.loads((ROOT/'ui/data/joint-monitor.json').read_text())
    if abs(time.time()*1000-state['timestamp_ms']) > 3000:
        raise RuntimeError('Joint stream is stale')
    raw = state['raw_positions']
    angles = degrees_from_raw(raw, user_cal)
    # Constructing the LeRobot bus does not connect to the hardware.
    robot = SO101Follower(SO101FollowerConfig(port='COM7', id='follower_com7', calibration_dir=cal_dir, use_degrees=True))
    lerobot = robot.bus._normalize({user_cal[name]['id']:raw[name] for name in JOINTS})
    normalization_difference = max(abs(angles[n]-lerobot[user_cal[n]['id']]) for n in JOINTS)
    tcp = tool_pose(raw, user_cal)
    jaw_tip = tcp @ np.array([.001, 0., .0063, 1.])
    urdf = ET.parse(ROOT/'models/so101/so101_new_calib.urdf').getroot()
    frame_joint = urdf.find("joint[@name='gripper_frame_joint']")
    origin = frame_joint.find('origin')
    meshes = sorted({m.get('filename') for m in urdf.findall('.//mesh')})
    missing = [m for m in meshes if not (ROOT/'models/so101'/m).exists()]
    cameras = {}
    for name in ('head', 'wrist'):
        stream = json.loads((ROOT/'ui/data'/f'{name}-camera-state.json').read_text())
        frame = cv2.imread(str(ROOT/'ui/data'/f'{name}-camera.jpg'))
        cameras[name] = {'index':stream['camera'], 'age_s':round(time.time()-stream['timestamp_ms']/1000, 2),
                         'frame_size_px':None if frame is None else [frame.shape[1], frame.shape[0]]}
    author_intrinsics = json.loads((ROOT/'calibration/camera_intrinsics.json').read_text())
    report = {
        'motor_calibration': {'user_file':str(cal_dir/'follower_com7.json'),
                              'user_sha256':digest(user_bytes), 'repo_calibration_sha256':digest(repo_bytes),
                              'same_as_repo':digest(user_bytes)==digest(repo_bytes),
                              'normalization_max_difference_deg':normalization_difference},
        'tcp': {'reference':'gripper_frame_link origin', 'gripper_frame_joint_xyz_m':origin.get('xyz'),
                'gripper_frame_joint_rpy_rad':origin.get('rpy'), 'model_tcp_xyz_base_mm':(tcp[:3,3]*1000).tolist(),
                'repo_nominal_fixed_jaw_tip_tcp_m':[.001,0.,.0063],
                'nominal_fixed_jaw_tip_xyz_base_mm':(jaw_tip[:3]*1000).tolist(),
                'tcp_physical_contact_verified_for_user':False,
                'pads':'Friction coverings: impact on gap, contacts and collision not yet measured.'},
        'model': {'referenced_mesh_count':len(meshes), 'missing_mesh_count':len(missing),
                  'missing_meshes':missing},
        'cameras':cameras,
        'repo_intrinsics_size_px':[author_intrinsics['image_width'], author_intrinsics['image_height']],
        'repo_handeye_and_table_calibration_apply_to_user':False,
        'head_to_base_physically_verified':False,
        'wrist_to_tool_physically_verified':False,
        'physical_ik_verified':False,
        'motion_sent':False
    }
    path = ROOT/'data/user_verification'
    path.mkdir(parents=True, exist_ok=True)
    (path/'setup_audit.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()

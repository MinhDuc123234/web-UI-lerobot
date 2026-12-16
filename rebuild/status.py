"""Report read-only readiness and FK from the user's actual calibration."""
import json
import time
from pathlib import Path

from rebuild.kinematics import ROOT, tool_pose


def read_live(path, max_age_s=3):
    try:
        obj = json.loads(path.read_text())
        if abs(time.time()*1000-obj['timestamp_ms']) > max_age_s*1000:
            return None
        return obj
    except (OSError, ValueError, KeyError):
        return None


def main():
    config = json.loads((ROOT/'rebuild/config.json').read_text())
    DATA = ROOT/'ui/data'
    cal_id = config['robot']['calibration_id']
    cal_path = Path.home()/'.cache/huggingface/lerobot/calibration/robots/so_follower'/f'{cal_id}.json'
    calibration = json.loads(cal_path.read_text())
    joints = read_live(DATA/'joint-monitor.json')
    cameras = {name:read_live(DATA/f'{name}-camera-state.json') for name in ('head','wrist')}
    missing = []
    if not config['robot'].get('tcp_physically_verified', False):
        missing.append('physical verification of nominal URDF TCP')
    if not config['robot'].get('joint_zeros_physically_verified', False):
        missing.append('physical verification of FK joint references')
    if config['table']['image_to_base_calibration'] is None:
        missing.append('head-camera table-to-robot calibration')
    missing += ['wrist-camera calibration', 'object grasp geometry', 'collision-checked motion']
    result = {'port':config['robot']['port'], 'calibration_id':cal_id,
              'camera_indices':{k:None if v is None else v.get('camera') for k,v in cameras.items()},
              'joints_live':joints is not None, 'missing':missing,
              'motion_enabled':False}
    if joints:
        T = tool_pose(joints['raw_positions'], calibration,
                      config['robot']['tool_tip_offset_m'], config['robot']['joint_zero_offsets_deg'])
        result['urdf_tool_xyz_mm'] = (T[:3,3]*1000).tolist()
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()

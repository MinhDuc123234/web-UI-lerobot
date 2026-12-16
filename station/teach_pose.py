"""Record a manually positioned SO-101 pose, without commanding the robot.

Requires the read-only joint monitor. Saved poses are not validated motions.
"""
import argparse
import hashlib
import json
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('name', choices=('approach', 'grasp', 'lift', 'place'))
    args = parser.parse_args()
    state = json.loads((ROOT/'ui/data/joint-monitor.json').read_text())
    if abs(time.time()*1000 - state['timestamp_ms']) > 2000:
        raise SystemExit('Joint stream is stale; no pose recorded')
    cal_path = Path.home()/'.cache/huggingface/lerobot/calibration/robots/so_follower/follower_com7.json'
    calibration = cal_path.read_bytes()
    limits = json.loads(calibration)
    raw = state['raw_positions']
    if set(raw) != set(limits):
        raise SystemExit('Joint names do not match calibration')
    if any(not limits[k]['range_min'] <= raw[k] <= limits[k]['range_max'] for k in limits):
        raise SystemExit('A joint is outside its calibrated range; no pose recorded')
    folder = ROOT/'data/taught_poses'
    folder.mkdir(parents=True, exist_ok=True)
    pose = {'name': args.name, 'captured_at_ms': state['timestamp_ms'], 'raw_positions': raw,
            'calibration_sha256': hashlib.sha256(calibration).hexdigest(),
            'verified_for_motion': False, 'note': 'Recorded pose only; path, loads and gripper force not verified.'}
    path = folder/(args.name+'.json')
    path.write_text(json.dumps(pose, indent=2))
    if args.name == 'approach':
        (ROOT/'ui/data/taught-approach.json').write_text(json.dumps(pose))
    print(f'Recorded {args.name} to {path}. No command sent.')


if __name__ == '__main__':
    main()

"""Record one read-only camera/joint sample; does not move or enable the arm."""
import argparse
import json
import time
from pathlib import Path
import cv2
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='COM7')
    parser.add_argument('--id', default='follower_com7')
    parser.add_argument('--pixel', nargs=2, type=float, metavar=('X', 'Y'), required=True)
    args = parser.parse_args()
    state = json.loads((ROOT / 'ui/data/head-camera-state.json').read_text())
    if time.time() * 1000 - state['timestamp_ms'] > 2000:
        raise SystemExit('Head camera image is stale')
    image = cv2.imread(str(ROOT / 'ui/data/head-camera.jpg'))
    if image is None:
        raise SystemExit('Cannot read head camera image')
    cal = Path.home() / '.cache/huggingface/lerobot/calibration/robots/so_follower'
    robot = SO101Follower(SO101FollowerConfig(port=args.port, id=args.id, calibration_dir=cal, disable_torque_on_disconnect=False))
    robot.bus.connect()
    try:
        raw = robot.bus.sync_read('Present_Position', normalize=False)
        valid = robot.bus.is_calibrated
    finally:
        robot.bus.disconnect(disable_torque=False)
    if not valid:
        raise SystemExit('Motor calibration does not match')
    folder = ROOT / 'data/user_calibration'
    folder.mkdir(parents=True, exist_ok=True)
    name = time.strftime('%Y%m%d_%H%M%S')
    image_path = folder / f'{name}.jpg'
    cv2.imwrite(str(image_path), image)
    sample = {'timestamp_ms': time.time()*1000, 'camera_timestamp_ms': state['timestamp_ms'],
              'camera_index': state['camera'], 'pixel_estimate': args.pixel, 'pixel_verified': False,
              'raw_positions': {k: int(v) for k, v in raw.items()}, 'calibration_id': args.id,
              'image': image_path.name, 'table_contact_verified': False}
    sample_path = folder / f'{name}.json'
    sample_path.write_text(json.dumps(sample, indent=2))
    print(f'Saved {sample_path}')


if __name__ == '__main__':
    main()

"""Publish read-only follower joint positions for the camera UI."""
import argparse
import json
import time
from pathlib import Path
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from so101_kinematics import degrees_from_raw, forward_kinematics
from robot_config import CAL_DIR, PORT, ROBOT_ID

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default=PORT)
    parser.add_argument('--id', default=ROBOT_ID)
    args = parser.parse_args()
    folder = CAL_DIR
    calibration = json.loads((folder/f'{args.id}.json').read_text())
    robot = SO101Follower(SO101FollowerConfig(port=args.port, id=args.id, calibration_dir=folder, disable_torque_on_disconnect=False))
    robot.bus.connect()
    try:
        print('Read-only joint monitor connected.', flush=True)
        while True:
            raw = robot.bus.sync_read('Present_Position', normalize=False)
            torque = robot.bus.sync_read('Torque_Enable', normalize=False)
            angles = degrees_from_raw(raw, calibration)
            tool = forward_kinematics(angles)
            data = {'timestamp_ms': time.time()*1000, 'joint_degrees': angles,
                    'raw_positions': {k:int(v) for k,v in raw.items()},
                    'torque_enabled': {k:bool(int(v)) for k,v in torque.items()},
                    'fk_tool_mm': [float(v * 1000) for v in tool[:3, 3]]}
            temp = ROOT/'ui/data/joint-monitor.tmp'
            temp.write_text(json.dumps(data))
            try:
                temp.replace(ROOT/'ui/data/joint-monitor.json')
            except PermissionError:
                pass
            time.sleep(.2)
    except KeyboardInterrupt:
        pass
    finally:
        robot.bus.disconnect(disable_torque=False)


if __name__ == '__main__':
    main()

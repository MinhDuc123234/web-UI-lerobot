"""Print live raw joint encoder values without commanding servo motion."""
import argparse
import time

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from robot_config import PORT, READ_CAL_DIR, READ_ROBOT_ID

NAMES = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default=PORT)
    parser.add_argument('--all', action='store_true', help='Show all six motors')
    args = parser.parse_args()
    robot = SO101Follower(SO101FollowerConfig(port=args.port, id=READ_ROBOT_ID,
        calibration_dir=READ_CAL_DIR, disable_torque_on_disconnect=False))
    robot.bus.connect()
    try:
        if not robot.bus.is_calibrated:
            raise RuntimeError('Calibration LeLab does not match the servos')
        names = NAMES if args.all else ('elbow_flex',)
        print('Read-only; Ctrl+C to stop. No torque changes.', flush=True)
        previous = None
        while True:
            values = robot.bus.sync_read('Present_Position', normalize=False)
            parts = []
            for name in names:
                value = int(values[name])
                delta = 0 if previous is None else value - previous[name]
                parts.append(f'{name}={value:4d} ({delta:+d})')
            print('  '.join(parts), flush=True)
            previous = {name: int(values[name]) for name in names}
            time.sleep(.2)
    except KeyboardInterrupt:
        print('\nStopped.', flush=True)
    finally:
        robot.bus.disconnect(disable_torque=False)


if __name__ == '__main__':
    main()

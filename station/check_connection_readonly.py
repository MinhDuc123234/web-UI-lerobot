"""Read motor positions and torque without modifying calibration or commanding motion."""
import json
from dataclasses import asdict
from pathlib import Path

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from robot_config import PORT, READ_CAL_DIR, READ_ROBOT_ID

robot = SO101Follower(SO101FollowerConfig(port=PORT, id=READ_ROBOT_ID,
    calibration_dir=READ_CAL_DIR, disable_torque_on_disconnect=False))
bus = robot.bus
bus.connect()
try:
    result = {'port': PORT, 'calibration_matches': bool(bus.is_calibrated)}
    try:
        actual = {name: asdict(value) for name, value in bus.read_calibration().items()}
        candidates = []
        for folder in (READ_CAL_DIR, Path(__file__).resolve().parents[1] / 'calibration'):
            for path in folder.glob('*.json'):
                try:
                    value = json.loads(path.read_text(encoding='utf-8'))
                    if value == actual:
                        candidates.append(str(path))
                except (OSError, ValueError):
                    pass
        result['matching_calibration_files'] = candidates
    except Exception as exc:
        result['calibration_read_error'] = f'{type(exc).__name__}: {exc}'
    for field in ('Present_Position', 'Torque_Enable', 'Present_Voltage', 'Hardware_Error_Status'):
        try:
            result[field] = {name: int(value) for name, value in bus.sync_read(field, normalize=False).items()}
        except Exception as exc:
            result[field] = {'error': f'{type(exc).__name__}: {exc}'}
    print(json.dumps(result, indent=2))
finally:
    bus.disconnect(disable_torque=False)

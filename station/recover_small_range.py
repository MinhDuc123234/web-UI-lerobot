"""Move slightly out-of-range follower joints gently back inside calibration."""
import json
import sys
import time
from pathlib import Path

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from robot_config import PORT, READ_CAL_DIR, READ_ROBOT_ID, load_active_calibration
from so101_kinematics import JOINTS

stop_path = Path(sys.argv[1])
calibration = load_active_calibration()
if any(calibration[n]['range_min'] >= calibration[n]['range_max'] for n in JOINTS):
    raise RuntimeError('Dải calibration UI không hợp lệ; hãy đo lại')
robot = SO101Follower(SO101FollowerConfig(
    port=PORT, id=READ_ROBOT_ID, calibration_dir=READ_CAL_DIR,
    disable_torque_on_disconnect=False,
))
bus = robot.bus
bus.connect()
saved = {}
commanded = []
try:
    if not bus.is_calibrated:
        raise RuntimeError('Calibration servo không khớp EEPROM')
    if stop_path.exists():
        raise RuntimeError('Đã dừng trước khi kiểm tra servo')
    raw = {n: int(v) for n, v in bus.sync_read('Present_Position', normalize=False).items()}
    corrections = {}
    for name in JOINTS:
        lo = int(calibration[name]['range_min'])
        hi = int(calibration[name]['range_max'])
        value = raw[name]
        if value < lo:
            if lo - value > 5:
                raise RuntimeError(f'{name} vượt quá xa dải calibration; cần kiểm tra')
            corrections[name] = min(lo + 8, hi)
        elif value > hi:
            if value - hi > 5:
                raise RuntimeError(f'{name} vượt quá xa dải calibration; cần kiểm tra')
            corrections[name] = max(hi - 8, lo)
    if corrections:
        torque = bus.sync_read('Torque_Enable', normalize=False)
        mode = bus.sync_read('Operating_Mode', normalize=False)
        if any(int(mode[n]) != 0 for n in corrections):
            raise RuntimeError('Servo không ở chế độ vị trí')
        for name in corrections:
            saved[name] = {
                'Acceleration': int(bus.read('Acceleration', name, normalize=False, num_retry=1)),
                'Goal_Velocity': int(bus.read('Goal_Velocity', name, normalize=False, num_retry=1)),
            }
        if stop_path.exists():
            raise RuntimeError('Đã dừng trước khi đưa servo vào dải')
        for name, target in corrections.items():
            if stop_path.exists():
                raise RuntimeError('Đã dừng trước khi đưa servo vào dải')
            bus.write('Acceleration', name, 30, normalize=False, num_retry=1)
            bus.write('Goal_Velocity', name, 30, normalize=False, num_retry=1)
            if not int(torque[name]):
                # Capture the current position as the goal before enabling
                # torque, so a stale goal is not applied when torque turns on.
                present = int(bus.read('Present_Position', name, normalize=False, num_retry=1))
                if abs(present - raw[name]) > 5:
                    raise RuntimeError(f'{name} đã đổi vị trí; hãy thử lại')
                bus.write('Goal_Position', name, present, normalize=False, num_retry=1)
                if stop_path.exists():
                    raise RuntimeError('Đã dừng trước khi bật torque')
                bus.enable_torque([name], num_retry=1)
                if int(bus.read('Torque_Enable', name, normalize=False, num_retry=1)) != 1:
                    raise RuntimeError(f'Không xác nhận được torque của {name}')
                if stop_path.exists():
                    raise RuntimeError('Đã dừng trước khi đưa servo vào dải')
            commanded.append(name)
            bus.write('Goal_Position', name, target, normalize=False, num_retry=1)
        deadline = time.monotonic() + 4.0
        while True:
            if stop_path.exists():
                raise RuntimeError('Đã dừng khi đưa servo vào dải')
            current = bus.sync_read('Present_Position', normalize=False)
            if all(abs(int(current[n]) - corrections[n]) <= 2 and
                   calibration[n]['range_min'] <= int(current[n]) <= calibration[n]['range_max']
                   for n in corrections):
                break
            if time.monotonic() >= deadline:
                raise RuntimeError('Không xác nhận được servo đã trở lại dải calibration')
            time.sleep(.05)
        if stop_path.exists():
            raise RuntimeError('Đã dừng khi đưa servo vào dải')
        bus.sync_write('Goal_Position', {n: int(current[n]) for n in corrections}, normalize=False)
    print(json.dumps({'corrected': corrections}, ensure_ascii=True), flush=True)
except Exception:
    if commanded:
        try:
            current = bus.sync_read('Present_Position', normalize=False)
            bus.sync_write('Goal_Position', {n: int(current[n]) for n in commanded}, normalize=False)
        except Exception:
            pass
    raise
finally:
    for name, settings in saved.items():
        for register, value in settings.items():
            try:
                bus.write(register, name, value, normalize=False, num_retry=1)
            except Exception:
                pass
    bus.disconnect(disable_torque=False)

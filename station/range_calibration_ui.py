"""Record UI-only follower calibration without writing servo EEPROM or LeLab files."""
import datetime
import hashlib
import json
import os
import shutil
import sys
import time
from pathlib import Path

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from robot_config import PORT, READ_CAL_DIR, READ_CAL_FILE, READ_ROBOT_ID
from so101_kinematics import JOINTS

NAMES = (*JOINTS, 'gripper')
ROOT = Path(__file__).resolve().parents[1]
UI_FILE = ROOT / 'calibration' / 'ui_only_follower.json'
UI_META = ROOT / 'calibration' / 'ui_only_follower_meta.json'
mode = sys.argv[1]

def emit(state, **values):
    print(json.dumps({'state': state, **values}, ensure_ascii=True), flush=True)

class CalibrationDiscontinuityError(RuntimeError):
    def __init__(self, joint):
        self.joint = joint
        super().__init__(f'Motor discontinuity: {joint}. Đưa tất cả khớp về trung gian và đo lại')

robot = SO101Follower(SO101FollowerConfig(port=PORT, id=READ_ROBOT_ID,
    calibration_dir=READ_CAL_DIR, disable_torque_on_disconnect=False))
bus = robot.bus
bus.connect()
try:
    if not bus.is_calibrated:
        raise RuntimeError('Calibration servo không khớp LeLab; chưa thể đọc chính xác')
    def require_off():
        torque = bus.sync_read('Torque_Enable', normalize=False)
        if any(int(torque[n]) for n in NAMES):
            raise RuntimeError('Hãy đỡ tay và tắt torque cả 6 servo trước khi calibration')
    def read_raw():
        values = bus.sync_read('Present_Position', normalize=False)
        if any(n not in values for n in NAMES):
            raise RuntimeError('Không đọc được đủ 6 servo')
        return {n: int(values[n]) for n in NAMES}
    require_off()
    source_bytes = READ_CAL_FILE.read_bytes()
    source_hash = hashlib.sha256(source_bytes).hexdigest()
    if mode == 'record':
        stop_path, candidate_path = Path(sys.argv[2]), Path(sys.argv[3])
        first = read_raw()
        time.sleep(.2)
        middle = read_raw()
        if any(not 0 <= middle[n] <= 4095 or abs(first[n]-middle[n]) > 4 for n in NAMES):
            raise RuntimeError('Tư thế chưa ổn định; đặt 6 khớp ở trung gian, giữ yên rồi thử lại')
        # Virtual homing matches the middle-as-2047 coordinate used by LeLab,
        # without changing the actual motor offsets or LeLab calibration.
        previous_raw = middle.copy()
        previous = {n: 2047 for n in NAMES}
        sample = previous.copy()
        mins, maxs = previous.copy(), previous.copy()
        raw_mins, raw_maxs = middle.copy(), middle.copy()
        while not stop_path.exists():
            require_off()
            raw = read_raw()
            sample = {}
            for n in NAMES:
                if not 0 <= raw[n] <= 4095:
                    raise RuntimeError(f'Không đọc được vị trí hợp lệ của {n}')
                value = (raw[n] - middle[n] + 2047) % 4096
                if abs(value - previous[n]) > 2000 or abs(raw[n] - previous_raw[n]) > 2000:
                    raise CalibrationDiscontinuityError(n)
                sample[n] = value
                previous[n], previous_raw[n] = value, raw[n]
                mins[n], maxs[n] = min(mins[n], value), max(maxs[n], value)
                raw_mins[n], raw_maxs[n] = min(raw_mins[n], raw[n]), max(raw_maxs[n], raw[n])
            emit('recording', format_version=3, positions=sample, mins=mins, maxs=maxs)
            time.sleep(.05)
        if stop_path.read_text(encoding='utf-8').strip() == 'cancel':
            emit('cancelled')
        else:
            if any(mins[n] == maxs[n] for n in NAMES):
                raise RuntimeError('Có khớp chưa được di chuyển; hãy đo lại đủ 6 khớp')
            candidate = {'format_version': 3, 'source_sha256': source_hash,
                'robot_id': READ_ROBOT_ID, 'port': PORT, 'mins': mins, 'maxs': maxs,
                'raw_mins': raw_mins, 'raw_maxs': raw_maxs, 'middle_raw': middle}
            candidate_path.write_text(json.dumps(candidate, indent=2), encoding='utf-8')
            emit('recorded', format_version=3, positions=sample, mins=mins, maxs=maxs)
    elif mode == 'apply':
        candidate_path = Path(sys.argv[2])
        candidate = json.loads(candidate_path.read_text(encoding='utf-8'))
        if candidate.get('format_version') != 3:
            raise RuntimeError('Phiên đo cũ không dành riêng cho UI; hãy đo lại')
        if candidate['source_sha256'] != source_hash or candidate['robot_id'] != READ_ROBOT_ID or candidate['port'] != PORT:
            raise RuntimeError('Calibration hoặc cổng đã đổi từ lúc đo; hãy đo lại')
        source = json.loads(source_bytes)
        current = read_raw()
        local = {}
        for n in NAMES:
            lo, hi = int(candidate['raw_mins'][n]), int(candidate['raw_maxs'][n])
            if not (0 <= lo < hi <= 4095 and lo <= current[n] <= hi):
                raise RuntimeError(f'Dải {n} không hợp lệ hoặc tư thế hiện tại ngoài dải')
            local[n] = dict(source[n], range_min=lo, range_max=hi)
        if UI_FILE.exists():
            backup_dir = ROOT / 'calibration' / 'ui_only_backups'
            backup_dir.mkdir(parents=True, exist_ok=True)
            stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
            shutil.copy2(UI_FILE, backup_dir / f'ui_only_follower_{stamp}.json')
        # Record provenance with the calibration, so a changed LeLab profile
        # cannot silently make the UI encoder coordinates invalid.
        meta = {'source_sha256': source_hash, 'robot_id': READ_ROBOT_ID,
                'calibration_sha256': hashlib.sha256(json.dumps(local, sort_keys=True).encode()).hexdigest(),
                'middle_raw': candidate['middle_raw']}
        marker = ROOT / 'ui' / 'data' / 'camera_calibration_invalidated.json'
        marker.write_text(json.dumps({'reason': 'UI servo calibration changed'}), encoding='utf-8')
        for dest, data in ((UI_META, meta), (UI_FILE, local)):
            tmp = dest.with_name(dest.name + '.tmp')
            tmp.write_text(json.dumps(data, indent=2), encoding='utf-8')
            os.replace(tmp, dest)
        candidate_path.unlink(missing_ok=True)
        emit('applied', path=str(UI_FILE))
    else:
        raise ValueError('Thao tác không hợp lệ')
except Exception as error:
    emit('error', message=str(error), joint=getattr(error, 'joint', None))
    sys.exit(1)
finally:
    bus.disconnect(disable_torque=False)

"""Local UI follower profile imported from the user's LeLab arm_new_v2 calibration."""
from pathlib import Path
import json
import re
import hashlib

ROOT = Path(__file__).resolve().parents[1]
PORT_CONFIG = ROOT/'config'/'robot_port.json'
PORT = 'COM7'
if PORT_CONFIG.exists():
    configured_port = json.loads(PORT_CONFIG.read_text(encoding='utf-8')).get('port', '')
    if not re.fullmatch(r'COM[1-9][0-9]*', configured_port, re.IGNORECASE):
        raise ValueError('Cổng robot đã lưu không hợp lệ')
    PORT = configured_port.upper()
ROBOT_ID = 'ui_follower'  # imported LeLab profile, kept separate in the repository
CAL_DIR = ROOT/'calibration'
IMPORTED_CAL_FILE = CAL_DIR/f'{ROBOT_ID}.json'
SAVED_CAL_FILE = CAL_DIR/'ui_follower_calibrated.json'
CAL_FILE = SAVED_CAL_FILE if SAVED_CAL_FILE.exists() else IMPORTED_CAL_FILE
READ_ROBOT_ID = 'arm_new_right'  # verified to match the connected COM7 motor EEPROM
PROFILE_SELECTOR = CAL_DIR/'active_profile.json'
ACTIVE_PROFILE = None
if PROFILE_SELECTOR.exists():
    ACTIVE_PROFILE = json.loads(PROFILE_SELECTOR.read_text(encoding='utf-8')).get('name')
    if not isinstance(ACTIVE_PROFILE, str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,64}', ACTIVE_PROFILE):
        raise ValueError('Tên hồ sơ calibration không hợp lệ')
READ_CAL_DIR = (CAL_DIR/'profiles'/ACTIVE_PROFILE if ACTIVE_PROFILE else
                Path.home()/'.cache/huggingface/lerobot/calibration/robots/so_follower')
READ_CAL_FILE = READ_CAL_DIR/f'{READ_ROBOT_ID}.json'
UI_ONLY_CAL_FILE = READ_CAL_DIR/f'ui_{ACTIVE_PROFILE}.json' if ACTIVE_PROFILE else CAL_DIR/'ui_only_follower.json'
UI_ONLY_META_FILE = READ_CAL_DIR/'metadata.json' if ACTIVE_PROFILE else CAL_DIR/'ui_only_follower_meta.json'

def load_active_calibration():
    """Return UI-only ranges, or LeLab's ranges if none were saved in UI."""
    source_bytes = READ_CAL_FILE.read_bytes()
    source = json.loads(source_bytes)
    if not UI_ONLY_CAL_FILE.exists() and not UI_ONLY_META_FILE.exists():
        return source
    if not UI_ONLY_CAL_FILE.exists() or not UI_ONLY_META_FILE.exists():
        raise RuntimeError('Calibration UI chưa đầy đủ; hãy đo lại')
    meta = json.loads(UI_ONLY_META_FILE.read_text(encoding='utf-8'))
    local = json.loads(UI_ONLY_CAL_FILE.read_text(encoding='utf-8'))
    if meta.get('source_sha256') != hashlib.sha256(source_bytes).hexdigest():
        raise RuntimeError('Calibration LeLab đã đổi; hãy đo lại calibration UI')
    if meta.get('calibration_sha256') != hashlib.sha256(json.dumps(local, sort_keys=True).encode()).hexdigest():
        raise RuntimeError('Calibration UI không khớp metadata; hãy đo lại')
    for name, original in source.items():
        if name not in local or any(local[name].get(k) != original.get(k) for k in ('id','drive_mode','homing_offset')):
            raise RuntimeError(f'Calibration UI không khớp servo: {name}')
        if not 0 <= local[name]['range_min'] < local[name]['range_max'] <= 4095:
            raise RuntimeError(f'Dải calibration UI không hợp lệ: {name}')
    return local


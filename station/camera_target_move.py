"""Move the five follower arm joints slowly to a precomputed camera target."""
import json
import sys
import time
from pathlib import Path

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
import numpy as np
from robot_config import PORT, READ_CAL_DIR, READ_ROBOT_ID, load_active_calibration
from robot_model import FIXED_JAW_TIP_IN_TOOL_M
from so101_kinematics import JOINTS, degrees_from_raw, forward_kinematics

request = json.loads(Path(sys.argv[1][1:]).read_text(encoding='utf-8') if sys.argv[1].startswith('@') else sys.argv[1])
stop_path = Path(sys.argv[2])
waypoints = request['waypoints']
if not waypoints:
    raise ValueError('Không có đường đi')
start_expected = {n: int(request['start_raw'][n]) for n in JOINTS}

def stop_action():
    try:
        return stop_path.read_text(encoding='utf-8').strip() or 'stop'
    except FileNotFoundError:
        return None

def event(state, message, **extra):
    print(json.dumps({'state': state, 'message': message, **extra}, ensure_ascii=True), flush=True)

model_calibration = load_active_calibration()
table_z = float(request['table_z_model_m'])

def estimated_height_mm(actual):
    angles = degrees_from_raw(actual, model_calibration)
    tip = forward_kinematics(angles) @ np.array([*FIXED_JAW_TIP_IN_TOOL_M, 1.0])
    return float((tip[2] - table_z) * 1000)

def report_progress(actual, phase, label, waiting=None):
    height = estimated_height_mm(actual)
    zone = 'near_table' if height <= 20 else 'clear'
    message = f'{label} · TCP ước tính cách mặt bàn {height:.0f} mm'
    if zone == 'near_table':
        message += ' · GẦN MẶT BÀN (ước tính)'
    if waiting:
        message += ' · Đang chờ: ' + ', '.join(waiting)
    event('moving', message, phase=phase, estimated_height_mm=height, zone=zone)

robot = SO101Follower(SO101FollowerConfig(port=PORT, id=READ_ROBOT_ID,
    calibration_dir=READ_CAL_DIR, disable_torque_on_disconnect=False))
bus = robot.bus
bus.connect()
engaged = False
saved_motion_settings = {}
gripper_engaged = False
gripper_saved_torque_limit = None
# Experimental raw servo values, not calibrated grasp force in newtons.
GRIPPER_TORQUE_LIMIT = 250
MOTION_GOAL_VELOCITY = 272
command = None
goal = None
last_phase = None
try:
    def initial_stop():
        action = stop_action()
        if not action:
            return False
        if action == 'release':
            bus.disable_torque([*JOINTS, 'gripper'], num_retry=1)
            state = bus.sync_read('Torque_Enable', normalize=False)
            if any(int(state[n]) for n in (*JOINTS, 'gripper')):
                raise RuntimeError('Chưa xác nhận tắt torque tất cả servo')
            event('released', 'Đã dừng và tắt torque cả 6 servo')
        else:
            event('stopped', 'Đã dừng trước khi bật torque')
        return True
    if initial_stop():
        sys.exit(0)
    if not bus.is_calibrated:
        raise RuntimeError('Calibration servo không khớp EEPROM')
    for waypoint in waypoints:
        if waypoint.get('action') in ('gripper_open', 'gripper_close'):
            value = int(waypoint['gripper_raw'])
            if not model_calibration['gripper']['range_min'] <= value <= model_calibration['gripper']['range_max']:
                raise RuntimeError('Ngàm ngoài dải calibration')
        else:
            for name in JOINTS:
                value = int(waypoint['raw'][name])
                if not model_calibration[name]['range_min'] <= value <= model_calibration[name]['range_max']:
                    raise RuntimeError(f'{name} ngoài dải calibration')
    mode = bus.sync_read('Operating_Mode', normalize=False)
    if any(int(mode[n]) != 0 for n in JOINTS):
        raise RuntimeError('Servo không ở chế độ vị trí')
    current = {k: int(v) for k,v in bus.sync_read('Present_Position', normalize=False).items()}
    if max(abs(current[n] - start_expected[n]) for n in JOINTS) > 15:
        raise RuntimeError('Robot đã đổi vị trí; hãy chọn điểm lại')
    start = {n: current[n] for n in JOINTS}
    if initial_stop():
        sys.exit(0)
    bus.sync_write('Goal_Position', start, normalize=False)
    # Acceleration and Goal_Velocity are temporary RAM register settings.
    for name in JOINTS:
        saved_motion_settings[name] = {
            'Acceleration': int(bus.read('Acceleration', name, normalize=False, num_retry=1)),
            'Goal_Velocity': int(bus.read('Goal_Velocity', name, normalize=False, num_retry=1)),
        }
    if initial_stop():
        sys.exit(0)
    for name in JOINTS:
        bus.write('Acceleration', name, 254, normalize=False, num_retry=1)
        bus.write('Goal_Velocity', name, MOTION_GOAL_VELOCITY, normalize=False, num_retry=1)
        if (int(bus.read('Acceleration', name, normalize=False, num_retry=1)) != 254 or
                int(bus.read('Goal_Velocity', name, normalize=False, num_retry=1)) != MOTION_GOAL_VELOCITY):
            raise RuntimeError(f'{name}: không xác nhận được tốc độ/tăng tốc')
    if initial_stop():
        sys.exit(0)
    bus.enable_torque(list(JOINTS), num_retry=1)
    engaged = True
    bus.sync_write('Goal_Position', start, normalize=False)
    def check_stop():
        action = stop_action()
        if not action:
            return
        if action == 'release':
            bus.disable_torque([*JOINTS, 'gripper'], num_retry=1)
            states = bus.sync_read('Torque_Enable', normalize=False)
            if any(int(states[n]) for n in (*JOINTS, 'gripper')):
                raise RuntimeError('Chưa xác nhận tắt torque tất cả servo')
            event('released', 'Đã dừng và tắt torque cả 6 servo')
        else:
            current = bus.sync_read('Present_Position', normalize=False)
            bus.sync_write('Goal_Position', {n:int(current[n]) for n in JOINTS}, normalize=False)
            if gripper_engaged:
                bus.write('Goal_Position', 'gripper', int(current['gripper']), normalize=False, num_retry=1)
            event('stopped', 'Đã dừng; tay đang giữ vị trí')
        sys.exit(0)
    check_stop()
    # Stream intermediate waypoints without waiting for every motor to stop.
    phase_labels = {'wrist_prepare': 'Servo 4 chuẩn bị tư thế', 'lift': 'Đang nâng tay',
                    'align_gripper': 'Đang chỉnh ngàm theo calibration',
                    'across': 'Đang di chuyển ngang', 'shift_left': 'Đang dịch trái và lên theo camera',
                    'lower': 'Đang hạ tay',
                    'lift_with_object': 'Đang nâng vật', 'retract': 'Đang rút tay trên cao',
                    'carry_to_drop': 'Đang mang vật tới điểm thả',
                    'lower_to_drop': 'Đang hạ vật xuống điểm thả',
                    'lift_after_drop': 'Đang nâng ngàm khỏi điểm thả',
                    'rise_before_retract': 'Đang chỉnh cao độ trước khi thu tay',
                    'approach_rest': 'Đang đến vị trí nghỉ',
                    'return': 'Đang trở về rest pose đã lưu'}
    last_phase = None
    last_report = 0.0
    for waypoint in waypoints:
        action = waypoint.get('action')
        batch_index = waypoint.get('batch_index')
        if batch_index is not None and batch_index != getattr(event, 'batch_index', None):
            event.batch_index = batch_index
            event('moving', f'Đang gắp và thả vật {batch_index}/{request.get("batch_count", "?")}')
        if action in ('gripper_open', 'gripper_close'):
            check_stop()
            if action == 'gripper_close':
                # Give the arm time to reach the grasp point before closing.
                event('moving', 'Chờ tay tới điểm gắp trước khi đóng ngàm', phase='grasp_wait')
                wait_until = time.monotonic() + 3.5
                while time.monotonic() < wait_until:
                    check_stop()
                    time.sleep(min(.05, max(0, wait_until - time.monotonic())))
            name = 'gripper'
            last_phase = waypoint['phase']
            if not gripper_engaged:
                if int(bus.read('Operating_Mode', name, normalize=False, num_retry=1)) != 0:
                    raise RuntimeError('Ngàm không ở chế độ vị trí')
                saved_motion_settings[name] = {
                    'Acceleration': int(bus.read('Acceleration', name, normalize=False, num_retry=1)),
                    'Goal_Velocity': int(bus.read('Goal_Velocity', name, normalize=False, num_retry=1)),
                }
                gripper_saved_torque_limit = int(bus.read('Torque_Limit', name, normalize=False, num_retry=1))
                if gripper_saved_torque_limit <= 0:
                    raise RuntimeError('Giới hạn torque ngàm hiện tại không hợp lệ')
                grip_limit = min(gripper_saved_torque_limit, GRIPPER_TORQUE_LIMIT)
                actual_grip = int(bus.read('Present_Position', name, normalize=False, num_retry=1))
                if abs(actual_grip - int(current[name])) > 15:
                    raise RuntimeError('Ngàm đã đổi vị trí từ lúc lập kế hoạch')
                bus.write('Goal_Position', name, actual_grip, normalize=False, num_retry=1)
                bus.write('Torque_Limit', name, grip_limit, normalize=False, num_retry=1)
                bus.write('Acceleration', name, 254, normalize=False, num_retry=1)
                bus.write('Goal_Velocity', name, MOTION_GOAL_VELOCITY, normalize=False, num_retry=1)
                if (int(bus.read('Torque_Limit', name, normalize=False, num_retry=1)) != grip_limit or
                    int(bus.read('Acceleration', name, normalize=False, num_retry=1)) != 254 or
                    int(bus.read('Goal_Velocity', name, normalize=False, num_retry=1)) != MOTION_GOAL_VELOCITY):
                    raise RuntimeError('Không xác nhận được cấu hình chuyển động ngàm')
                check_stop()
                bus.enable_torque([name], num_retry=1)
                gripper_engaged = True
            grip_start = int(bus.read('Present_Position', name, normalize=False, num_retry=1))
            grip_goal = int(waypoint['gripper_raw'])
            label = ('Đang hé ngàm để nhả vật' if waypoint['phase'] == 'release_relief' else
                     'Đang mở ngàm' if action == 'gripper_open' else 'Đang đóng ngàm')
            event('moving', label, phase=last_phase)
            bus.write('Goal_Position', name, grip_goal, normalize=False, num_retry=1)
            deadline = time.monotonic() + 4.0
            last_position = grip_start
            stationary_since = None
            while True:
                check_stop()
                grip_pos = int(bus.read('Present_Position', name, normalize=False, num_retry=1))
                if abs(grip_pos - grip_goal) <= 12:
                    break
                now = time.monotonic()
                if abs(grip_pos - last_position) > 2:
                    last_position = grip_pos
                    stationary_since = None
                else:
                    moving = int(bus.read('Moving', name, normalize=False, num_retry=1))
                    if moving == 0:
                        stationary_since = stationary_since or now
                    else:
                        stationary_since = None
                if action == 'gripper_close' and stationary_since is not None and now - stationary_since >= .4:
                    if abs(grip_pos - grip_start) < 12:
                        raise RuntimeError('Ngàm không di chuyển khi đóng')
                    # Keep the calibrated close target active so the gripper
                    # maintains its limited closing force against the object.
                    event('moving', 'Ngàm giữ lực đóng tại vật; tiếp tục chuỗi gắp',
                          phase=last_phase, gripper_position=grip_pos)
                    break
                if now >= deadline:
                    if action == 'gripper_close':
                        event('moving', 'Ngàm hết thời gian; giữ lệnh đóng và tiếp tục',
                              phase=last_phase, gripper_position=grip_pos)
                        break
                    raise RuntimeError('Ngàm mở quá thời gian cho phép')
                time.sleep(.08)
            continue
        goal = {n: int(waypoint['raw'][n]) for n in JOINTS}
        if waypoint['phase'] != last_phase:
            last_phase = waypoint['phase']
            event('moving', phase_labels.get(last_phase, 'Đang di chuyển'), phase=last_phase)
        check_stop()
        actual = bus.sync_read('Present_Position', normalize=False)
        now = time.monotonic()
        command = goal.copy()
        bus.sync_write('Goal_Position', command, normalize=False)
        if now - last_report >= .3:
            report_progress(actual, last_phase, phase_labels.get(last_phase, 'Đang di chuyển'))
            last_report = now
        # A short fixed interval paces the stream; STOP remains responsive.
        deadline = time.monotonic() + .12
        while time.monotonic() < deadline:
            check_stop()
            time.sleep(min(.03, max(0, deadline - time.monotonic())))
        hold_seconds = float(waypoint.get('hold_after_seconds', 0))
        if hold_seconds:
            if not 0 < hold_seconds <= 3:
                raise ValueError('Thời gian quan sát không hợp lệ')
            event('moving', 'Đã ra lệnh nâng tay; chờ quan sát vật gắp', phase='inspect_grasp')
            hold_until = time.monotonic() + hold_seconds
            while time.monotonic() < hold_until:
                check_stop()
                time.sleep(min(.05, max(0, hold_until - time.monotonic())))
        start = goal
    # Keep the final target active while the arm is moving. Do not replace it
    # with the current position after a fixed delay.
    event('moving', 'Đang hoàn tất thu tay', phase='finish_retract')
    final_started = time.monotonic()
    final_deadline = final_started + 15.0
    while True:
        check_stop()
        moving = bus.sync_read('Moving', normalize=False)
        now = time.monotonic()
        if now - final_started >= .3 and all(int(moving[n]) == 0 for n in JOINTS):
            break
        if now >= final_deadline:
            raise RuntimeError('Không hoàn tất thu tay trong thời gian cho phép')
        time.sleep(.05)
    actual = bus.sync_read('Present_Position', normalize=False)
    check_stop()
    height = estimated_height_mm(actual)
    error = {n: int(actual[n]) - goal[n] for n in JOINTS}
    bus.sync_write('Goal_Position', {n: int(actual[n]) for n in JOINTS}, normalize=False)
    event('done', 'Đã dừng sau chặng thu tay; vị trí và vật gắp cần được xác minh.',
          estimated_height_mm=height, zone='near_table' if height <= 20 else 'clear',
          position_error_raw=error)
except Exception as error:
    diagnostic = {}
    if engaged:
        try:
            actual = bus.sync_read('Present_Position', normalize=False)
            diagnostic = {'phase': last_phase, 'command_raw': command,
                          'target_waypoint_raw': goal,
                          'actual_raw': {n: int(actual[n]) for n in JOINTS}}
            bus.sync_write('Goal_Position', {n:int(actual[n]) for n in JOINTS}, normalize=False)
            if gripper_engaged:
                bus.write('Goal_Position', 'gripper', int(actual['gripper']), normalize=False, num_retry=1)
        except Exception:
            pass
    event('error', str(error), diagnostic=diagnostic)
    sys.exit(1)
finally:
    # Once torque was enabled, preserve the reduced limit until explicitly
    # changed; restoring a higher value could increase grip force unexpectedly.
    if gripper_saved_torque_limit is not None and not gripper_engaged:
        try:
            bus.write('Torque_Limit', 'gripper', gripper_saved_torque_limit, normalize=False, num_retry=1)
        except Exception as restore_error:
            event('error', f'Không khôi phục được giới hạn torque ngàm: {restore_error}')
    for name, settings in saved_motion_settings.items():
        for register, value in settings.items():
            try:
                bus.write(register, name, value, normalize=False, num_retry=1)
            except Exception as restore_error:
                event('error', f'Không khôi phục được {register} của {name}: {restore_error}')
    bus.disconnect(disable_torque=False)

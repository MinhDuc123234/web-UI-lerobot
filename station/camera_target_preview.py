"""Read-only camera target preview using the saved, unverified planar calibration."""
import json
import math
import sys
import time
from pathlib import Path

timing_start = time.perf_counter()
timings = {}

import cv2
import numpy as np
from scipy.optimize import least_squares
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from robot_config import ACTIVE_PROFILE, PORT, READ_CAL_DIR, READ_ROBOT_ID, load_active_calibration
from robot_model import FIXED_JAW_TIP_IN_TOOL_M
from so101_kinematics import JOINTS, degrees_from_raw, forward_kinematics
from calibration_grid import grid_location, image_to_grid_matrix, interpolate_offsets
from wrist_roll_reference import saved_wrist_roll

data = json.loads(sys.argv[1])
IK_POSITION_TOLERANCE_MM = 30.0
root = Path(__file__).resolve().parents[1]
offsets = json.loads((root / 'config/grasp_offsets.json').read_text(encoding='utf-8'))
def height_setting(key):
    value = offsets[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'Cấu hình {key} phải là số hữu hạn')
    return float(value)
drop_height = offsets['cao_tcp_khi_tha_so_voi_ban_mm']
if isinstance(drop_height, bool) or not isinstance(drop_height, (int, float)) or not math.isfinite(drop_height):
    raise ValueError('Cao độ thả phải là số hữu hạn')
if (root / 'ui/data/camera_calibration_invalidated.json').exists():
    raise ValueError('Calibration servo đã đổi; reset và ghi lại 5 điểm camera trước khi gắp')
samples = json.loads((root / 'ui/data/camera_head_samples.json').read_text(encoding='utf-8'))
if len(samples.get('points', [])) < 5 or 'candidate' not in samples:
    raise ValueError('Cần đủ 5 điểm calibration')
if (data['width'], data['height']) != (samples['width'], samples['height']):
    raise ValueError('Độ phân giải camera đã đổi; calibration không còn khớp')
pixel = np.asarray(data['pixel'], dtype=float)
if pixel.shape != (2,) or not np.isfinite(pixel).all():
    raise ValueError('Điểm ảnh không hợp lệ')
grid_matrix = image_to_grid_matrix(samples)
pick_cell, pick_offsets = interpolate_offsets(grid_matrix, pixel, offsets['o'], 'gap')
pick_right = pick_offsets['phai_anh_mm']
if data.get('retry_grasp') is True:
    pick_right += 5.0
pick_up = pick_offsets['len_anh_mm']
pick_base_x = pick_offsets['hieu_chinh_robot_x_mm']
pick_base_y = pick_offsets['hieu_chinh_robot_y_mm']
pick_height = height_setting('cao_tcp_khi_gap_so_voi_ban_mm')
polygon = cv2.convexHull(np.array([p['pixel'] for i,p in enumerate(samples['points']) if p.get('role', 'validation' if i == 4 else 'calibration') != 'validation'], np.float32))
outside_calibration = cv2.pointPolygonTest(polygon, tuple(float(v) for v in pixel), False) < 0
matrix = np.asarray(samples['candidate']['pixel_to_robot_xy'], dtype=float)
coords = matrix @ np.r_[pixel, 1.0]
if not np.isfinite(coords).all() or abs(coords[2]) < 1e-8:
    raise ValueError('Điểm không có tọa độ hợp lệ')
xy = coords[:2] / coords[2]
drop_xy = None
drop_cell = None
drop_point = data.get('drop_point')
if drop_point is not None:
    if (not isinstance(drop_point, dict) or not isinstance(drop_point.get('pixel'), list) or
        len(drop_point['pixel']) != 2 or
        not all(math.isfinite(float(v)) for v in drop_point['pixel']) or
        drop_point.get('width') != samples['width'] or drop_point.get('height') != samples['height']):
        raise ValueError('Điểm thả không hợp lệ hoặc độ phân giải camera không khớp calibration')
    drop_pixel = np.asarray(drop_point['pixel'], dtype=float)
    if np.any(drop_pixel < 0) or drop_pixel[0] >= samples['width'] or drop_pixel[1] >= samples['height']:
        raise ValueError('Điểm thả nằm ngoài ảnh camera')
    if cv2.pointPolygonTest(polygon, tuple(float(v) for v in drop_pixel), False) < 0:
        raise ValueError('Điểm thả nằm ngoài vùng calibration camera')
    drop_coords = matrix @ np.r_[drop_pixel, 1.0]
    if not np.isfinite(drop_coords).all() or abs(drop_coords[2]) < 1e-8:
        raise ValueError('Không đổi được điểm thả sang tọa độ robot')
    drop_xy = drop_coords[:2] / drop_coords[2]
    if drop_point is not None:
        drop_up = matrix @ np.array([drop_pixel[0], drop_pixel[1] - 1., 1.])
        if not np.isfinite(drop_up).all() or abs(drop_up[2]) < 1e-8:
            raise ValueError('Không quy đổi được hướng lên của điểm thả')
        direction = drop_up[:2] / drop_up[2] - drop_xy
        length = float(np.linalg.norm(direction))
        drop_left = matrix @ np.array([drop_pixel[0] - 1., drop_pixel[1], 1.])
        if not np.isfinite(drop_left).all() or abs(drop_left[2]) < 1e-8:
            raise ValueError('Không quy đổi được hướng trái của điểm thả')
        left = drop_left[:2] / drop_left[2] - drop_xy
        left_length = float(np.linalg.norm(left))
        if length < 1e-9 or left_length < 1e-9:
            raise ValueError('Không quy đổi được hướng lên của điểm thả')
        drop_group = 'tha_yolo' if drop_point.get('source') == 'yolo_drop' else 'tha_cham_tay'
        drop_cell, drop_offsets = interpolate_offsets(grid_matrix, drop_pixel, offsets['o'], drop_group)
        drop_xy = (drop_xy + direction * (drop_offsets['len_anh_mm'] / (1000 * length))
                   - left * (drop_offsets['phai_anh_mm'] / (1000 * left_length)))
        shifted_drop = np.linalg.solve(matrix, np.r_[drop_xy, 1.])
        if not np.isfinite(shifted_drop).all() or abs(shifted_drop[2]) < 1e-8:
            raise ValueError('Không quy đổi được điểm thả sau khi dịch')
        shifted_drop = shifted_drop[:2] / shifted_drop[2]
        grid_location(grid_matrix, shifted_drop)
        if cv2.pointPolygonTest(polygon, tuple(float(v) for v in shifted_drop), False) < 0:
            raise ValueError('Điểm thả sau khi dịch lên nằm ngoài vùng calibration')
selected_xy = xy.copy()
# Convert image-left and image-up through the calibration homography, then
# apply the requested offsets in the table plane.
left_coords = matrix @ np.array([pixel[0] - 1., pixel[1], 1.])
if not np.isfinite(left_coords).all() or abs(left_coords[2]) < 1e-8:
    raise ValueError('Không quy đổi được hướng trái của camera')
left_direction = left_coords[:2] / left_coords[2] - selected_xy
left_norm = float(np.linalg.norm(left_direction))
if left_norm < 1e-9:
    raise ValueError('Không quy đổi được hướng trái của camera')
up_coords = matrix @ np.array([pixel[0], pixel[1] - 1., 1.])
if not np.isfinite(up_coords).all() or abs(up_coords[2]) < 1e-8:
    raise ValueError('Không quy đổi được hướng trên của camera')
up_direction = up_coords[:2] / up_coords[2] - selected_xy
up_norm = float(np.linalg.norm(up_direction))
if up_norm < 1e-9:
    raise ValueError('Không quy đổi được hướng trên của camera')
# Empirical bbox alignment from the current live TCP read and the halogen bbox.
# The measured TCP was +24.4 mm X / -4.3 mm Y from the projected bbox center,
# so shift the requested grasp target by the inverse correction.
bbox_alignment_offset_mm = np.array([pick_base_x, pick_base_y], dtype=float)
# Set the total grasp shift to 5 mm image-right from the bbox center, in
# addition to the empirical base-frame alignment.
xy = (selected_xy + bbox_alignment_offset_mm / 1000.0
      - left_direction * (pick_right / (1000 * left_norm)) + up_direction * (pick_up / (1000 * up_norm)))
shifted_pixel_h = np.linalg.solve(matrix, np.r_[xy, 1.])
if not np.isfinite(shifted_pixel_h).all() or abs(shifted_pixel_h[2]) < 1e-8:
    raise ValueError('Không quy đổi được vị trí gắp sau khi dịch')
shifted_pixel = shifted_pixel_h[:2] / shifted_pixel_h[2]
grid_location(grid_matrix, shifted_pixel)
if cv2.pointPolygonTest(polygon, tuple(float(v) for v in shifted_pixel), False) < 0:
    raise ValueError('Điểm gắp sau khi dịch trái và lên nằm ngoài vùng calibration')
z = float(np.median([p['tcp_xyz_m'][2] for p in samples['points']])) + 0.06
target = np.r_[xy, z]
calibration = load_active_calibration()
if len(sys.argv) == 3 and sys.argv[2] == '--planned-seed':
    raw = json.loads(sys.stdin.read())
else:
    robot = SO101Follower(SO101FollowerConfig(port=PORT, id=READ_ROBOT_ID, calibration_dir=READ_CAL_DIR,
                                                disable_torque_on_disconnect=False))
    robot.bus.connect()
    try:
        if not robot.bus.is_calibrated:
            raise ValueError('Calibration servo không khớp')
        raw = {k: int(v) for k,v in robot.bus.sync_read('Present_Position', normalize=False).items()}
    finally:
        robot.bus.disconnect(disable_torque=False)
lo = np.array([calibration[n]['range_min'] for n in JOINTS], dtype=float)
hi = np.array([calibration[n]['range_max'] for n in JOINTS], dtype=float)
if np.any(lo >= hi):
    raise ValueError('Dải calibration UI không hợp lệ; hãy đo lại')
seed = np.array([raw[n] for n in JOINTS], dtype=float)
if np.any(seed < lo) or np.any(seed > hi):
    raise ValueError('Vị trí khớp hiện tại ngoài dải calibration')

def tip(values):
    state = dict(raw, **dict(zip(JOINTS, values)))
    return (forward_kinematics(degrees_from_raw(state, calibration)) @
            np.array([*FIXED_JAW_TIP_IN_TOOL_M, 1.0]))[:3]

def jaw_axis(values):
    state = dict(raw, **dict(zip(JOINTS, values)))
    return forward_kinematics(degrees_from_raw(state, calibration))[:3, 2]

def residual(values):
    return np.r_[(tip(values) - target) * 1000, (values - seed) * 0.002]

phase_start = time.perf_counter()
result = least_squares(residual, np.clip(seed, lo + .001, hi - .001), bounds=(lo, hi), max_nfev=300)
timings['preview_ik_s'] = time.perf_counter() - phase_start
goal = dict(raw, **dict(zip(JOINTS, result.x)))
error = float(np.linalg.norm(tip(result.x) - target) * 1000)
waypoints = []
if data.get('plan_motion'):
    # The recorded calibration samples define the wrist-roll orientation.
    roll_index = JOINTS.index('wrist_roll')
    roll_samples = [p.get('raw_positions', {}).get('wrist_roll') for p in samples['points']]
    if any(not isinstance(v, (int, float)) or not math.isfinite(v) for v in roll_samples):
        raise ValueError('Các điểm camera thiếu tư thế xoay ngàm; hãy ghi lại calibration')
    sample_reference_roll = int(round(float(np.median(roll_samples))))
    saved_roll = saved_wrist_roll(calibration)
    reference_roll = saved_roll if saved_roll is not None else sample_reference_roll
    roll_adjust_deg = offsets['o'][str(pick_cell)]['gap'].get('wrist_roll_them_do', 0)
    if isinstance(roll_adjust_deg, bool) or not isinstance(roll_adjust_deg, (int, float)) or not math.isfinite(roll_adjust_deg):
        raise ValueError(f'Góc wrist_roll ô {pick_cell} không hợp lệ')
    reference_roll = int(round(reference_roll + roll_adjust_deg * 4095 / 360))
    if not lo[roll_index] <= reference_roll <= hi[roll_index]:
        raise ValueError('Hướng ngàm khi calibration ngoài dải servo hiện tại')
    free_joints = [i for i in range(len(JOINTS)) if i != roll_index]

    def solve_with_calibration_roll(seed_q, objective):
        fixed = seed_q.copy()
        fixed[roll_index] = reference_roll
        def unpack(values):
            q = fixed.copy()
            q[free_joints] = values
            return q
        bounds = (lo[free_joints], hi[free_joints])
        start = np.clip(fixed[free_joints], bounds[0] + .001, bounds[1] - .001)
        def solve(values, budget):
            return least_squares(lambda v: objective(unpack(v)), values,
                bounds=bounds, max_nfev=budget, diff_step=1e-4, x_scale='jac')
        solution = solve(start, 300)
        if not solution.success and solution.status == 0 and np.isfinite(solution.x).all():
            # Exhausted evaluations: continue from the best candidate, rather
            # than rejecting a near-converged solution or accepting failure.
            solution = solve(np.clip(solution.x, bounds[0] + .001, bounds[1] - .001), 1000)
        result_q = unpack(solution.x)
        return solution, result_q

    # Make wrist_flex move first; the currently used setup opens by reducing its encoder.
    wrist_index = JOINTS.index('wrist_flex')
    prepared_q = seed.copy()
    prepared_q[wrist_index] = max(lo[wrist_index] + 5, seed[wrist_index] - 60)
    prepared_q[roll_index] = reference_roll
    if seed[wrist_index] - prepared_q[wrist_index] < 20:
        raise ValueError('Servo 4 không đủ hành trình để chuẩn bị tư thế')
    initial_arm = {n: int(round(v)) for n, v in zip(JOINTS, seed)}
    prepared_arm = {n: int(round(v)) for n, v in zip(JOINTS, prepared_q)}
    waypoints.append({'phase': 'wrist_prepare', 'raw': prepared_arm})
    gripper = calibration['gripper']
    if gripper['range_max'] - gripper['range_min'] < 100:
        raise ValueError('Dải ngàm không hợp lệ')
    # Open slightly wider while staying within the calibrated range.
    gripper_open_raw = min(gripper['range_min'] + 200, gripper['range_max'] - 5)
    gripper_wide_raw = min(gripper['range_min'] + 260, gripper['range_max'] - 5)
    waypoints.append({'phase': 'gripper_open', 'action': 'gripper_open',
                      'gripper_raw': int(gripper_open_raw)})
    current_xyz = tip(prepared_q)
    table_z = float(np.median([p['tcp_xyz_m'][2] for p in samples['points']]))
    grasp_z = table_z + pick_height / 1000
    drop_z = table_z + float(drop_height) / 1000
    drop_approach_z = drop_z + .15
    rest_path = (READ_CAL_DIR / 'rest_pose.json' if ACTIVE_PROFILE else root / 'calibration/ui_follower_rest_pose.json')
    if not rest_path.exists():
        raise ValueError('Chưa có rest pose cho tay này; đặt tay vào tư thế nghỉ và ghi rest pose trong Calibration')
    rest_pose = json.loads(rest_path.read_text(encoding='utf-8'))
    if rest_pose.get('robot_id') != READ_ROBOT_ID:
        raise ValueError('Rest pose không thuộc robot đang dùng')
    if ACTIVE_PROFILE and rest_pose.get('profile_name') != ACTIVE_PROFILE:
        raise ValueError('Rest pose không thuộc hồ sơ calibration hiện tại')
    rest_q = np.array([rest_pose['raw_positions'][name] for name in JOINTS], dtype=float)
    if saved_roll is not None:
        rest_q[roll_index] = saved_roll
    if not np.isfinite(rest_q).all() or np.any(rest_q < lo) or np.any(rest_q > hi):
        raise ValueError('Rest pose nằm ngoài dải calibration UI')
    rest_xyz = tip(rest_q)
    if len(sys.argv) == 3 and sys.argv[2] == '--planned-seed':
        # Later picks begin above a drop point. Return to a fixed travel height
        # before moving sideways instead of adding 30 mm on every new pick.
        travel_z = max(table_z + .18, float(rest_xyz[2]) + .02)
    else:
        travel_z = max(float(current_xyz[2]) + .03, table_z + .08,
                       float(rest_xyz[2]) + .02)
    ends = [(np.array([current_xyz[0], current_xyz[1], travel_z]), 'lift'),
            (np.array([selected_xy[0], selected_xy[1], travel_z]), 'across'),
            (np.array([xy[0], xy[1], travel_z]), 'shift_left'),
            (np.array([xy[0], xy[1], grasp_z]), 'lower')]
    previous_q = prepared_q.copy()
    previous_xyz = current_xyz.copy()
    travel_waypoints = []
    for end, phase in ends:
        phase_start = time.perf_counter()
        count = max(1, int(math.ceil(np.linalg.norm(end - previous_xyz) / .012)))
        origin = previous_xyz.copy()
        initial_axis = jaw_axis(previous_q)
        for i in range(1, count + 1):
            waypoint = origin + (end - origin) * i / count
            desired_axis = None
            if phase == 'across':
                blend = i / count
                desired_axis = (1 - blend) * initial_axis + blend * np.array([0., 0., -1.])
                axis_length = np.linalg.norm(desired_axis)
                if axis_length < 1e-6:
                    raise ValueError('Không tính được hướng ngàm an toàn cho chặng ngang')
                desired_axis /= axis_length
            elif phase in ('shift_left', 'lower'):
                desired_axis = np.array([0., 0., -1.])
            def waypoint_residual(values):
                position = (tip(values) - waypoint) * 1000
                orientation = [] if desired_axis is None else (jaw_axis(values) - desired_axis) * 40
                return np.r_[position, orientation, (values - previous_q) * .002]
            if phase in ('lift', 'across', 'shift_left', 'lower'):
                solved, solved_q = solve_with_calibration_roll(previous_q, waypoint_residual)
            else:
                solved = least_squares(waypoint_residual, np.clip(previous_q, lo + .001, hi - .001),
                                       bounds=(lo, hi), max_nfev=300)
                solved_q = solved.x
            position_tolerance_mm = IK_POSITION_TOLERANCE_MM
            if not solved.success or np.linalg.norm(tip(solved_q) - waypoint) * 1000 > position_tolerance_mm:
                error_mm = float(np.linalg.norm(tip(solved_q) - waypoint) * 1000)
                near_limits = [name for j, name in enumerate(JOINTS)
                               if min(solved_q[j] - lo[j], hi[j] - solved_q[j]) <= 10]
                xyz_mm = ', '.join(f'{value * 1000:.1f}' for value in waypoint)
                raise ValueError(
                    f'Không tìm được IK cho chặng {phase}, điểm {i}/{count}; robot chưa chạy. '
                    f'Đích XYZ robot ({xyz_mm}) mm; cao so với mặt bàn '
                    f'{(waypoint[2] - table_z) * 1000:.1f} mm; sai số vị trí {error_mm:.1f} mm '
                    f'(giới hạn {position_tolerance_mm:g} mm); solver thành công: {solved.success}; '
                    f'trạng thái solver: {solved.status}; số lần tính: {solved.nfev}; '
                    f'khớp gần giới hạn: {", ".join(near_limits) if near_limits else "không có"}; '
                    f'wrist_roll cố định: {reference_roll}.'
                )
            previous_q = solved_q
            travel_waypoints.append({'phase': phase, 'raw': {n: int(round(v)) for n, v in zip(JOINTS, previous_q)}})
        previous_xyz = end
        if phase == 'lift':
            hover = tip(previous_q)
            def align_residual(values):
                return np.r_[(tip(values) - hover) * 1000, (values - previous_q) * .002]
            aligned, aligned_q = solve_with_calibration_roll(previous_q, align_residual)
            if not aligned.success or np.linalg.norm(tip(aligned_q) - hover) * 1000 > IK_POSITION_TOLERANCE_MM:
                raise ValueError('Không xoay được ngàm theo hướng calibration; robot chưa chạy')
            previous_q = aligned_q
            travel_waypoints.append({'phase': 'align_gripper', 'raw': {n: int(round(v)) for n, v in zip(JOINTS, previous_q)}})
        if phase == 'shift_left':
            travel_waypoints.append({'phase': 'gripper_open', 'action': 'gripper_open',
                                     'gripper_raw': int(gripper_wide_raw)})
        timings[f'{phase}_s'] = time.perf_counter() - phase_start
    waypoints.extend(travel_waypoints)
    waypoints.append({'phase': 'gripper_close', 'action': 'gripper_close',
                      'gripper_raw': int(gripper['range_min'] + 5)})
    # Lift first, travel above the saved rest pose, then approach its position.
    retreat_q = previous_q.copy()
    retreat_xyz = tip(retreat_q)
    # After closing the gripper, lift the TCP about 200 mm above the planned
    # grasp height; keep the existing safe travel clearance if it is higher.
    retreat_z = max(travel_z + .04, grasp_z + .20)
    retract_z = min(retreat_z, max(travel_z + .04, table_z + .18))
    retreat_ends = [
        (np.array([xy[0], xy[1], retreat_z]), 'lift_with_object'),
        (np.array([xy[0], xy[1], retract_z]), 'lower'),
    ]
    if drop_xy is not None:
        retreat_ends.extend([
            (np.array([drop_xy[0], drop_xy[1], drop_approach_z]), 'carry_to_drop'),
            (np.array([drop_xy[0], drop_xy[1], drop_z]), 'lower_to_drop'),
            (np.array([drop_xy[0], drop_xy[1], drop_approach_z]), 'lift_after_drop'),
        ])
        if drop_approach_z != retract_z and data.get('return_to_rest', True):
            retreat_ends.append((np.array([drop_xy[0], drop_xy[1], retract_z]), 'rise_before_retract'))
    return_to_rest = data.get('return_to_rest', True)
    if not isinstance(return_to_rest, bool) or (not return_to_rest and drop_xy is None):
        raise ValueError('Chỉ có thể bỏ qua rest pose khi đã chọn điểm thả')
    if return_to_rest:
        retreat_ends.extend([
            (np.array([rest_xyz[0], rest_xyz[1], retract_z]), 'retract'),
            (rest_xyz, 'approach_rest'),
        ])
    for end, phase in retreat_ends:
        phase_start = time.perf_counter()
        origin = retreat_xyz.copy()
        count = max(1, int(math.ceil(np.linalg.norm(end - origin) / .012)))
        for i in range(1, count + 1):
            target_retreat = origin + (end - origin) * i / count
            def retreat_residual(values):
                return np.r_[(tip(values) - target_retreat) * 1000, (values - retreat_q) * .002]
            solved, solved_q = solve_with_calibration_roll(retreat_q, retreat_residual)
            if not solved.success or np.linalg.norm(tip(solved_q) - target_retreat) * 1000 > IK_POSITION_TOLERANCE_MM:
                raise ValueError(f'Không tìm được IK cho chặng {phase}; robot chưa chạy')
            retreat_q = solved_q
            waypoint = {'phase': phase, 'raw': {n: int(round(v)) for n, v in zip(JOINTS, retreat_q)}}
            if phase == 'lift_with_object' and i == count:
                waypoint['hold_after_seconds'] = 2.0
            waypoints.append(waypoint)
            if phase == 'lower_to_drop' and i == count:
                waypoints.append({'phase': 'release_relief', 'action': 'gripper_open',
                                  'gripper_raw': int(gripper_open_raw)})
                waypoints.append({'phase': 'release_object', 'action': 'gripper_open',
                                  'gripper_raw': int(gripper_wide_raw)})
        retreat_xyz = end
        timings[f'{phase}_s'] = time.perf_counter() - phase_start
    # The position solver may find a different set of joint angles at the same
    # point. Blend to the recorded joint pose only if sampled tip clearance
    # stays above the table in the model.
    if return_to_rest:
        origin_q = retreat_q.copy()
        count = max(1, int(math.ceil(np.max(np.abs(rest_q - origin_q)) / 35.)))
        for i in range(1, count + 1):
            q = origin_q + (rest_q - origin_q) * i / count
            waypoints.append({'phase': 'return', 'raw': {n: int(round(v)) for n, v in zip(JOINTS, q)}})
timings['script_s'] = time.perf_counter() - timing_start
print(json.dumps({'target_xy_mm': (xy * 1000).tolist(), 'hover_z_model_mm': z * 1000,
                  'pick_cell': pick_cell, 'drop_cell': drop_cell, 'pick_offsets': pick_offsets,
                  'timings': timings,
                  'drop_xy_mm': (drop_xy * 1000).tolist() if drop_xy is not None else None,
                  'ik_error_mm': error, 'ik_ok': bool(result.success and error <= IK_POSITION_TOLERANCE_MM),
                  'start_raw': raw, 'goal_raw': {n: int(round(goal[n])) for n in JOINTS},
                  'waypoints': waypoints,
                  'table_z_model_m': float(np.median([p['tcp_xyz_m'][2] for p in samples['points']])),
                  'joint_degrees': degrees_from_raw(goal, calibration),
                  'validation_error_mm': samples['candidate']['validation_error_mm'],
                  'outside_calibration': bool(outside_calibration),
                  'collision_checked': False, 'motion_enabled': False}))

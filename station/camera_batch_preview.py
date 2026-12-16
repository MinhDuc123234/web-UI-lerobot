"""Plan every pick and place before starting motion."""
import json
import subprocess
import sys
from pathlib import Path

items = json.loads(sys.argv[1])
if not isinstance(items, list) or not items:
    raise ValueError('Chưa có cặp gắp và thả')
planner = Path(__file__).with_name('camera_target_preview.py')
combined = None
seed = None
for index, item in enumerate(items):
    request = dict(item, plan_motion=True, return_to_rest=index == len(items) - 1)
    args = [sys.executable, '-X', 'utf8', str(planner), json.dumps(request)]
    if seed is not None:
        args.append('--planned-seed')
    result = subprocess.run(args, input=json.dumps(seed) if seed is not None else None,
                            text=True, encoding='utf-8', capture_output=True, timeout=120)
    if result.returncode:
        raise RuntimeError(f'Cặp {index + 1}: {result.stderr[-1500:]}')
    plan = json.loads(result.stdout.strip().splitlines()[-1])
    if plan['outside_calibration'] or not plan['ik_ok']:
        raise ValueError(f'Cặp {index + 1}: điểm gắp ngoài calibration hoặc không có IK')
    if combined is None:
        combined = dict(plan)
        combined['waypoints'] = []
    seed = dict(plan['start_raw'])
    for waypoint in plan['waypoints']:
        if 'action' in waypoint:
            seed['gripper'] = waypoint['gripper_raw']
        else:
            seed.update(waypoint['raw'])
        waypoint['batch_index'] = index + 1
    combined['waypoints'].extend(plan['waypoints'])
combined['batch_count'] = len(items)
print(json.dumps(combined))

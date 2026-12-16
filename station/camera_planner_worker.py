"""Keep planning libraries loaded while handling one robot plan at a time."""
import contextlib
import importlib
import io
import json
import runpy
import sys
import time
import traceback
from pathlib import Path

station = Path(__file__).resolve().parent
with contextlib.redirect_stdout(sys.stderr):
    import cv2
    import numpy
    import scipy.optimize
    import lerobot.robots.so_follower
    import robot_config
    import so101_kinematics
for line in sys.stdin:
    try:
        request = json.loads(line)
        start = time.perf_counter()
        output = io.StringIO()
        original_argv = sys.argv
        try:
            importlib.reload(robot_config)
            sys.argv = [str(station / 'recover_small_range.py'), request['stop_file']]
            with contextlib.redirect_stdout(output):
                runpy.run_path(sys.argv[0], run_name='__main__')
            recovery_s = time.perf_counter() - start
            output = io.StringIO()
            script = 'camera_batch_preview.py' if request['batch'] else 'camera_target_preview.py'
            sys.argv = [str(station / script), json.dumps(request['input'])]
            with contextlib.redirect_stdout(output):
                runpy.run_path(sys.argv[0], run_name='__main__')
            plan = json.loads(output.getvalue().strip().splitlines()[-1])
        finally:
            sys.argv = original_argv
        print(json.dumps({'plan': plan, 'recovery_s': recovery_s,
                          'planner_s': time.perf_counter() - start - recovery_s}), flush=True)
    except Exception:
        print(json.dumps({'error': traceback.format_exc()}), flush=True)

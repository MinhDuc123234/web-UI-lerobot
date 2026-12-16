"""Observe the manual elbow range from the existing read-only joint stream.

This does not change calibration or issue motor commands. Stop with Ctrl+C.
"""
import json
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'ui/data'


def main():
    lowest = highest = None
    while True:
        try:
            state = json.loads((DATA/'joint-monitor.json').read_text())
            if abs(time.time()*1000 - state['timestamp_ms']) > 2000:
                time.sleep(.2)
                continue
            value = int(state['raw_positions']['elbow_flex'])
            lowest = value if lowest is None else min(lowest, value)
            highest = value if highest is None else max(highest, value)
            payload = {'timestamp_ms': time.time()*1000, 'current': value,
                       'observed_min': lowest, 'observed_max': highest,
                       'motor_written': False}
            tmp = DATA/'elbow-range.tmp'
            tmp.write_text(json.dumps(payload))
            try:
                tmp.replace(DATA/'elbow-range.json')
            except PermissionError:
                pass
        except (OSError, KeyError, ValueError):
            pass
        time.sleep(.1)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass

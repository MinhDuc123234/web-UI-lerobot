"""Read-only pen candidate in the local workspace; not a robot-base target."""
import json
import time
from pathlib import Path

import cv2
import numpy as np

from rebuild.kinematics import ROOT
from rebuild.table_geometry import pixel_to_base


def inspect_marks(reference, current, marks):
    """Return template-match evidence for each manually identified mark."""
    if reference is None or current is None or reference.shape != current.shape:
        return []
    reference = cv2.cvtColor(reference, cv2.COLOR_BGR2GRAY)
    current = cv2.cvtColor(current, cv2.COLOR_BGR2GRAY)
    h, w = reference.shape
    radius, search = 7, 6
    checks = []
    for name, (x, y) in marks.items():
        x, y = round(x), round(y)
        if x-radius-search < 0 or y-radius-search < 0 or x+radius+search >= w or y+radius+search >= h:
            checks.append({'name':name, 'stable':False, 'reason':'outside image'})
            continue
        template = reference[y-radius:y+radius+1, x-radius:x+radius+1]
        region = current[y-radius-search:y+radius+search+1, x-radius-search:x+radius+search+1]
        scores = cv2.matchTemplate(region, template, cv2.TM_CCOEFF_NORMED)
        _, score, _, loc = cv2.minMaxLoc(scores)
        shift = [loc[0]-search, loc[1]-search]
        checks.append({'name':name, 'stable':bool(np.isfinite(score) and score >= .65 and max(map(abs,shift)) <= 3),
                       'score':float(score), 'shift_px':shift})
    return checks


def marks_still_in_place(reference, current, marks):
    checks = inspect_marks(reference, current, marks)
    return len(checks) == len(marks) and all(x['stable'] for x in checks)


def candidate_center(objects):
    """Use a detector box containing the blue component; else return only blue-region centre."""
    pens = [o for o in objects if o.get('source') == 'colour' and o.get('center_px') is not None]
    if len(pens) != 1:
        raise ValueError('No unique blue region')
    p = np.asarray(pens[0]['center_px'], float)
    if p.shape != (2,) or not np.isfinite(p).all():
        raise ValueError('Invalid blue-region position')
    boxes = []
    for obj in objects:
        if obj.get('source') != 'model' or obj.get('box_px') is None:
            continue
        box = np.asarray(obj['box_px'], float)
        if box.shape != (4,) or not np.isfinite(box).all():
            continue
        x1,y1,x2,y2 = box
        if x2 > x1 and y2 > y1 and max(x2-x1,y2-y1)/min(x2-x1,y2-y1) >= 2.5 and x1 <= p[0] <= x2 and y1 <= p[1] <= y2:
            boxes.append(box)
    if len(boxes) == 1:
        box = boxes[0]
        return [(box[0]+box[2])/2, (box[1]+box[3])/2], 'detector_box_containing_blue_region'
    return p.tolist(), 'blue_region_only_not_object_center'


def main():
    folder = ROOT/'data/user_verification'
    ws = json.loads((folder/'workspace_calibration.json').read_text())
    camera = json.loads((ROOT/'ui/data/head-camera-state.json').read_text())
    vision = json.loads((ROOT/'ui/data/vision-state.json').read_text())
    if any(abs(time.time()*1000-x['timestamp_ms']) > 3000 for x in (camera,vision)):
        raise SystemExit('Camera or vision data is stale')
    if camera['camera'] != ws['camera_index_at_capture'] or ws['camera_pose_known_moved']:
        raise SystemExit('Camera identity or pose differs from the workspace calibration')
    reference = cv2.imread(str(folder/'head_marks.jpg'))
    current = cv2.imread(str(ROOT/'ui/data/head-camera.jpg'))
    if not marks_still_in_place(reference, current, ws['marked_points_px']):
        raise SystemExit('Cannot confirm that all table marks remain in the same camera positions')
    pixel, method = candidate_center(vision['objects'])
    mapping = {'image_to_base_xy':ws['image_to_workspace_xy'], 'image_hull_px':ws['image_hull_px']}
    xy = pixel_to_base(mapping,pixel)
    output = {'pixel':pixel, 'selection':method, 'workspace_cm':(xy*100).tolist(),
              'reference':'top-left mark; x right and y down in workspace',
              'timestamp_ms':time.time()*1000, 'robot_base_transform_known':False,
              'physical_validation_done':False, 'valid_for_robot_motion':False}
    (folder/'pen_location.json').write_text(json.dumps(output, indent=2))
    print(json.dumps(output, indent=2))


if __name__ == '__main__':
    main()

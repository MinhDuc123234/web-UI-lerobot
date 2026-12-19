"""Perspective-correct camera grid and continuous per-cell offsets."""
import math

import cv2
import numpy as np

ROWS, COLS = 4, 8
EXCLUDED = frozenset((28, 29))


def image_to_grid_matrix(samples):
    points = samples.get('points', [])
    if len(points) < 5:
        raise ValueError('Cần đủ 5 điểm camera để dựng lưới')
    corners = np.asarray([points[i]['pixel'] for i in (0, 1, 2, 3)], dtype=np.float32)
    outline = corners[[0, 1, 3, 2]]
    if (corners.shape != (4, 2) or not np.isfinite(corners).all() or
            not cv2.isContourConvex(outline) or cv2.contourArea(outline) < 500):
        raise ValueError('Bốn điểm biên camera phải tạo thành tứ giác hợp lệ theo thứ tự 1–4')
    matrix = cv2.getPerspectiveTransform(corners, np.array([[0, 0], [COLS, 0], [0, ROWS], [COLS, ROWS]], dtype=np.float32))
    if not np.isfinite(matrix).all() or abs(np.linalg.det(matrix)) < 1e-12:
        raise ValueError('Không dựng được lưới calibration camera')
    return matrix


def grid_location(matrix, pixel):
    point = np.asarray([*pixel, 1.0], dtype=float)
    uvw = matrix @ point
    if not np.isfinite(uvw).all() or abs(uvw[2]) < 1e-12:
        raise ValueError('Không xác định được ô camera')
    u, v = uvw[:2] / uvw[2]
    if u < -1e-6 or u > COLS + 1e-6 or v < -1e-6 or v > ROWS + 1e-6:
        raise ValueError('Vị trí nằm ngoài lưới calibration camera')
    u, v = min(max(float(u), 0.0), COLS), min(max(float(v), 0.0), ROWS)
    col, row = min(int(u), COLS - 1), min(int(v), ROWS - 1)
    cell = row * COLS + col + 1
    if cell in EXCLUDED:
        raise ValueError(f'Vị trí thuộc ô {cell}, vùng không gắp hoặc thả')
    return cell, u, v


def interpolate_offsets(matrix, pixel, zones, group):
    cell, u, v = grid_location(matrix, pixel)
    # Interpolate between cell centres. At edges use the nearest centre.
    x, y = min(max(u - .5, 0), COLS - 1), min(max(v - .5, 0), ROWS - 1)
    x0, y0 = math.floor(x), math.floor(y)
    x1, y1 = min(x0 + 1, COLS - 1), min(y0 + 1, ROWS - 1)
    weights = {}
    for cx, cy, weight in ((x0, y0, (1-(x-x0))*(1-(y-y0))),
                           (x1, y0, (x-x0)*(1-(y-y0))),
                           (x0, y1, (1-(x-x0))*(y-y0)),
                           (x1, y1, (x-x0)*(y-y0))):
        n = cy * COLS + cx + 1
        if n not in EXCLUDED and weight > 0:
            weights[n] = weights.get(n, 0) + weight
    if not weights:
        raise ValueError('Không có ô hợp lệ để nội suy offset')
    keys = ('phai_anh_mm', 'len_anh_mm', 'hieu_chinh_robot_x_mm', 'hieu_chinh_robot_y_mm') if group == 'gap' else ('phai_anh_mm', 'len_anh_mm')
    result = {}
    for key in keys:
        values = []
        for n, weight in weights.items():
            try:
                value = zones[str(n)][group][key]
            except (KeyError, TypeError) as exc:
                raise ValueError(f'Thiếu cấu hình ô {n}: {group}.{key}') from exc
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f'Cấu hình ô {n}: {group}.{key} không hợp lệ')
            values.append((value, weight))
        result[key] = sum(value * weight for value, weight in values) / sum(weight for _, weight in values)
    return cell, result

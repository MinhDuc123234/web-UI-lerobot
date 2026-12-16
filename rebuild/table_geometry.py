"""Map calibrated head-camera pixels to the table plane, without markers at runtime."""
import cv2
import numpy as np


def calibrate_plane(image_points, base_xy_m):
    pixels = np.asarray(image_points, dtype=np.float64)
    points = np.asarray(base_xy_m, dtype=np.float64)
    if pixels.ndim != 2 or pixels.shape[1:] != (2,) or points.shape != pixels.shape or len(pixels) < 4:
        raise ValueError('At least four matching 2D image and table points are required')
    if not np.isfinite(pixels).all() or not np.isfinite(points).all():
        raise ValueError('Points must be finite')
    hull = cv2.convexHull(pixels.astype(np.float32))
    if cv2.contourArea(hull) < 100:
        raise ValueError('Image points must cover a non-degenerate area')
    H, _ = cv2.findHomography(pixels, points, 0)
    if H is None or not np.isfinite(H).all() or abs(np.linalg.det(H)) < 1e-15:
        raise ValueError('Could not calculate a valid table mapping')
    return {'image_to_base_xy': H.tolist(), 'image_hull_px': hull.reshape(-1, 2).tolist(),
            'physically_verified': False}


def pixel_to_base(mapping, pixel):
    p = np.asarray(pixel, dtype=float)
    if p.shape != (2,) or not np.isfinite(p).all():
        raise ValueError('Pixel must contain two finite coordinates')
    hull = np.asarray(mapping['image_hull_px'], dtype=np.float32)
    if cv2.pointPolygonTest(hull, tuple(map(float, p)), False) < 0:
        raise ValueError('Pixel lies outside the calibrated table area')
    transformed = np.asarray(mapping['image_to_base_xy']) @ np.r_[p, 1.]
    if abs(transformed[2]) < 1e-12:
        raise ValueError('Invalid projective transform')
    return transformed[:2]/transformed[2]

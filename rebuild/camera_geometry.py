"""Camera-pixel rays in robot base coordinates; calibration is supplied explicitly."""
import cv2
import numpy as np


def pixel_on_plane(pixel, camera_matrix, distortion, T_base_camera, plane):
    """Intersect a calibrated pixel ray with n·X + d = 0, returning base-frame metres.

    T_base_camera maps camera-frame coordinates to the robot base frame.
    This function does not infer or validate any physical calibration.
    """
    p, K, dist, T, P = (np.asarray(x, float) for x in (pixel, camera_matrix, distortion, T_base_camera, plane))
    if p.shape != (2,) or K.shape != (3, 3) or T.shape != (4, 4) or P.shape != (4,):
        raise ValueError('Invalid pixel, camera matrix, transform or plane dimensions')
    if not all(np.isfinite(a).all() for a in (p, K, dist, T, P)) or K[0, 0] <= 0 or K[1, 1] <= 0:
        raise ValueError('Camera and geometry values must be finite and focal lengths positive')
    R = T[:3, :3]
    if not np.allclose(T[3], [0, 0, 0, 1], atol=1e-7) or not np.allclose(R.T @ R, np.eye(3), atol=1e-6) or not np.isclose(np.linalg.det(R), 1., atol=1e-6):
        raise ValueError('T_base_camera must be a rigid transform')
    normal = P[:3]
    if np.linalg.norm(normal) < 1e-12:
        raise ValueError('Invalid plane normal')
    point = cv2.undistortPoints(p.reshape(1, 1, 2), K, dist).reshape(2)
    direction = R @ np.r_[point, 1.]
    denominator = float(normal @ direction)
    if abs(denominator) < 1e-12:
        raise ValueError('Camera ray is parallel to the plane')
    origin = T[:3, 3]
    distance = -float(normal @ origin + P[3]) / denominator
    if distance <= 0:
        raise ValueError('Plane is behind the camera')
    return origin + distance*direction

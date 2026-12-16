"""Fit a planar workspace-to-robot registration from known point pairs.

This module does not acquire samples, move hardware, or certify physical accuracy.
The robot base XY plane and the work surface are assumed parallel.
"""
import numpy as np


def _fit(base_xy, workspace_xy):
    a = np.asarray(base_xy, float)
    b = np.asarray(workspace_xy, float)
    if a.shape != b.shape or a.ndim != 2 or a.shape[1] != 2 or len(a) < 3:
        raise ValueError('At least three matching 2D points are required')
    if not np.isfinite(a).all() or not np.isfinite(b).all():
        raise ValueError('Point pairs must be finite')
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    aa, bb = a-ca, b-cb
    if np.linalg.svd(aa, compute_uv=False)[-1] < .002 or np.linalg.svd(bb, compute_uv=False)[-1] < .002:
        raise ValueError('Point pairs must span an area, not a line')
    u, _, vt = np.linalg.svd(aa.T @ bb)
    # Image-derived workspace axes may be opposite-handed to base XY because
    # image Y points down. Select the best orthogonal 2D mapping, including a
    # reflection of coordinates; this is not a physical 3D rotation.
    R = vt.T @ u.T
    t = cb - R @ ca
    return R, t


def register_workspace(base_xy, workspace_xy):
    """Estimate workspace<-base XY rigid transform and independent residuals.

    Leave-one-out residuals require at least four well-spaced samples. The
    result is intentionally not marked physically verified or motion-ready.
    """
    a, b = np.asarray(base_xy, float), np.asarray(workspace_xy, float)
    R, t = _fit(a, b)
    predicted = (R @ a.T).T + t
    residuals = np.linalg.norm(predicted-b, axis=1)
    heldout = []
    if len(a) >= 4:
        for i in range(len(a)):
            keep = np.arange(len(a)) != i
            try:
                Ri, ti = _fit(a[keep], b[keep])
                heldout.append(float(np.linalg.norm(Ri @ a[i] + ti - b[i])))
            except ValueError:
                heldout.append(None)
    return {'R_workspace_base_xy':R.tolist(), 't_workspace_base_xy_m':t.tolist(),
            'workspace_axes_reflected_relative_to_base_xy':bool(np.linalg.det(R) < 0),
            'fit_rms_mm':float(np.sqrt(np.mean(residuals**2))*1000),
            'heldout_errors_mm':[None if v is None else v*1000 for v in heldout],
            'assumes_parallel_planes':True, 'physically_verified':False, 'motion_ready':False}


def workspace_to_base_xy(registration, point):
    p = np.asarray(point, float)
    if p.shape != (2,) or not np.isfinite(p).all():
        raise ValueError('Point must contain two finite coordinates')
    R = np.asarray(registration['R_workspace_base_xy'], float)
    t = np.asarray(registration['t_workspace_base_xy_m'], float)
    if R.shape != (2,2) or t.shape != (2,) or not np.allclose(R.T @ R, np.eye(2), atol=1e-6) or not np.isclose(abs(np.linalg.det(R)), 1., atol=1e-6):
        raise ValueError('Registration must be a planar orthogonal transform')
    return R.T @ (p-t)

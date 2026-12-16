"""Plan an object-centre approach from calibrated head pixels; no robot I/O."""
import numpy as np

from rebuild.kinematics import position_ik
from rebuild.table_geometry import pixel_to_base


def plan_object(raw, motor_calibration, pixel, table_mapping, *, table_z_m,
                grasp_height_m, fingertip_offset_m, joint_offsets_deg=None):
    """Compute position-only IK for a table-supported object, without motion.

    Calibration must have been independently physically verified. The return
    value is a candidate and still needs grasp orientation, collision and force
    planning before it can be executed.
    """
    if not table_mapping.get('physically_verified', False):
        raise ValueError('Table mapping has not been physically verified')
    if fingertip_offset_m is None:
        raise ValueError('Fingertip offset has not been calibrated')
    values = np.asarray([table_z_m, grasp_height_m], float)
    if not np.isfinite(values).all() or grasp_height_m < 0:
        raise ValueError('Invalid table or grasp height')
    xy = pixel_to_base(table_mapping, pixel)
    target = np.r_[xy, table_z_m + grasp_height_m]
    ik = position_ik(raw, motor_calibration, target,
                     tip_offset_m=fingertip_offset_m, joint_offsets_deg=joint_offsets_deg)
    return {'target_base_m': target.tolist(), 'ik': ik, 'motion_ready': False,
            'reason': 'Grasp orientation, collision clearance and gripper force not verified'}

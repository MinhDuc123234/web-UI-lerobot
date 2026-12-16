import json
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from rebuild.kinematics import tool_pose, position_ik
from rebuild.table_geometry import calibrate_plane, pixel_to_base
from rebuild.grasp_plan import plan_object
from rebuild.camera_geometry import pixel_on_plane
from rebuild.workspace_calibration import create_workspace
from rebuild.workspace_registration import register_workspace, workspace_to_base_xy
from rebuild.localize_pen import candidate_center


class RebuildTests(unittest.TestCase):
    def setUp(self):
        self.cal = json.loads((ROOT/'calibration/follower.json').read_text())
        self.raw = {k: (v['range_min']+v['range_max'])//2 for k,v in self.cal.items()}

    def test_fk_and_ik_roundtrip_to_reachable_position(self):
        other = dict(self.raw, shoulder_lift=self.raw['shoulder_lift']+35,
                     elbow_flex=self.raw['elbow_flex']-30)
        goal = tool_pose(other, self.cal)[:3, 3]
        result = position_ik(self.raw, self.cal, goal)
        self.assertTrue(result['ok'])
        self.assertLess(np.linalg.norm(np.array(result['predicted_m'])-goal), .001)
        self.assertFalse(result['collision_checked'])

    def test_tool_offset_is_rotated_into_base_frame(self):
        base = tool_pose(self.raw, self.cal)
        offset = np.array([.01, .02, .03])
        tip = tool_pose(self.raw, self.cal, tip_offset_m=offset)
        np.testing.assert_allclose(tip[:3, 3]-base[:3, 3], base[:3, :3] @ offset)

    def test_table_mapping_and_outside_rejection(self):
        pixels = [[10, 10], [110, 10], [110, 110], [10, 110]]
        base = [[0, 0], [.1, 0], [.1, .1], [0, .1]]
        mapping = calibrate_plane(pixels, base)
        np.testing.assert_allclose(pixel_to_base(mapping, [60, 60]), [.05, .05], atol=1e-7)
        with self.assertRaises(ValueError):
            pixel_to_base(mapping, [200, 200])

    def test_degenerate_table_points_rejected(self):
        with self.assertRaises(ValueError):
            calibrate_plane([[0, 0], [1, 0], [2, 0], [3, 0]], [[0, 0], [1, 0], [2, 0], [3, 0]])

    def test_object_plan_requires_verified_mapping(self):
        mapping = calibrate_plane([[0, 0], [100, 0], [100, 100], [0, 100]],
                                  [[0, 0], [.1, 0], [.1, .1], [0, .1]])
        with self.assertRaisesRegex(ValueError, 'physically verified'):
            plan_object(self.raw, self.cal, [50, 50], mapping, table_z_m=0,
                        grasp_height_m=.01, fingertip_offset_m=[0, 0, 0])

    def test_camera_ray_intersects_plane_in_base_frame(self):
        K = np.array([[1000., 0, 320], [0, 1000., 240], [0, 0, 1]])
        T = np.eye(4)
        T[:3, :3] = np.diag([1., -1., -1.])
        T[:3, 3] = [0, 0, 1]
        np.testing.assert_allclose(pixel_on_plane([420, 240], K, np.zeros(5), T, [0, 0, 1, 0]), [.1, 0, 0], atol=1e-9)
        with self.assertRaisesRegex(ValueError, 'behind'):
            pixel_on_plane([320, 240], K, np.zeros(5), np.eye(4), [0, 0, 1, 1])

    def test_camera_rejects_nonrigid_transform(self):
        bad = np.eye(4)
        bad[0, 0] = 2
        with self.assertRaisesRegex(ValueError, 'rigid'):
            pixel_on_plane([0, 0], np.eye(3), np.zeros(5), bad, [0, 0, 1, 0])

    def test_workspace_mapping_is_local_and_not_motion_verified(self):
        marks = {'camera_index':2, 'image_size_px':[640,480], 'marks_px':{
            'top_left':[10,10], 'top_right':[110,10], 'bottom_right':[110,110], 'bottom_left':[10,110]}}
        mapping = create_workspace(marks, 37, 47)
        self.assertFalse(mapping['robot_base_registration_done'])
        self.assertFalse(mapping['valid_for_robot_motion'])
        H = np.array(mapping['image_to_workspace_xy'])
        q = H @ np.array([110,110,1.])
        np.testing.assert_allclose(q[:2]/q[2], [.37,.47], atol=1e-7)

    def test_planar_registration_roundtrip_and_heldout(self):
        base = np.array([[0,0],[.1,0],[0,.1],[.1,.1]])
        angle = .4
        R = np.array([[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]])
        workspace = (R @ base.T).T + [.2,.3]
        registration = register_workspace(base, workspace)
        self.assertFalse(registration['physically_verified'])
        self.assertFalse(registration['motion_ready'])
        self.assertLess(max(registration['heldout_errors_mm']), 1e-8)
        np.testing.assert_allclose(workspace_to_base_xy(registration, workspace[1]), base[1], atol=1e-10)

    def test_planar_registration_rejects_collinear_points(self):
        with self.assertRaisesRegex(ValueError, 'span an area'):
            register_workspace([[0,0],[.1,0],[.2,0]], [[0,0],[.1,0],[.2,0]])

    def test_planar_registration_allows_opposite_handed_image_axes(self):
        base = np.array([[0,0],[.1,0],[0,.1],[.1,.1]])
        reflected = base @ np.diag([1.,-1.]) + [.2,.3]
        registration = register_workspace(base, reflected)
        self.assertTrue(registration['workspace_axes_reflected_relative_to_base_xy'])
        self.assertLess(registration['fit_rms_mm'], 1e-8)
        np.testing.assert_allclose(workspace_to_base_xy(registration, reflected[2]), base[2], atol=1e-10)

    def test_pen_center_fuses_color_with_elongated_detector_box(self):
        objects = [{'source':'colour', 'center_px':[70,50]},
                   {'source':'model', 'box_px':[0,40,100,60]},
                   {'source':'model', 'box_px':[1,1,10,10]}]
        point, method = candidate_center(objects)
        self.assertEqual(point, [50,50])
        self.assertEqual(method, 'detector_box_containing_blue_region')

    def test_pen_color_only_is_not_called_object_center(self):
        point, method = candidate_center([{'source':'colour','center_px':[7,5]}])
        self.assertEqual(point, [7,5])
        self.assertEqual(method, 'blue_region_only_not_object_center')


if __name__ == '__main__':
    unittest.main()

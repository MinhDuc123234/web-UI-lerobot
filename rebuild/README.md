# SO-101: head + wrist rebuild

This is an isolated, read-only foundation. The original station and user motor calibration are not replaced.

- `kinematics.py`: URDF FK and bounded position-only IK in the robot base frame.
- `table_geometry.py`: table-plane projection from measured image/base point correspondences, without a runtime tag.
- `camera_geometry.py`: calibrated camera pixel ray to robot-base table-plane intersection.
- `workspace_registration.py`, `record_registration_sample.py` and `estimate_registration.py`: record and evaluate tentative table-to-base correspondences without changing the URDF or moving the robot.
- `grasp_plan.py`: pixel -> table coordinate -> position IK, gated on physical calibration.
- `config.json`: COM7, two camera indices and deliberately unset physical calibration.

The motor calibration is `~/.cache/huggingface/lerobot/calibration/robots/so_follower/follower_com7.json`.
Use current encoder positions to evaluate FK; the default TCP is the existing URDF gripper-frame origin, with zero added offset.
This choice has not been physically verified for the user's grasp point. The orange coverings are friction pads, not a replacement gripper;
their effect on contact clearance and collision geometry remains unmeasured. Joint references, camera intrinsics, and camera/table/base
relationship have not been validated for this setup. Do not automatically apply calibration from the author's different robot.
Camera indices can change after reconnecting devices. Head-camera pixels identify points on the table only after planar calibration;
height, transparent objects, the wrist camera pose, collision checking and grasp selection require additional work.
No component in this directory sends motor commands. Do not use its mathematical IK output as a physical motion plan.

Run offline checks from the repository root:

```
.venv\Scripts\python.exe -m unittest tests.test_rebuild
```

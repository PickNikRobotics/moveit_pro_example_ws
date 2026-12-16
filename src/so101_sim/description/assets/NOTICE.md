# SO-101 meshes and MuJoCo model

Source: [`google-deepmind/mujoco_menagerie`](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/robotstudio_so101),
directory `robotstudio_so101`

Upstream commit: `c78175e250ba36b0c131b8886bdce64eb77bb22a`

License: Apache License 2.0; `LICENSE` in this directory is
`robotstudio_so101/LICENSE` at that commit, unmodified.

Menagerie derives its model from the
[The Robot Studio SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100/tree/main/Simulation/SO101)
SO-101 description; the mesh filenames are that description's part names.

Every STL file in this directory is byte-for-byte identical to the file of the
same name under `robotstudio_so101/assets/` at the commit above, verified by
Git blob hash:

- `base_motor_holder_so101_v1.stl`
- `base_so101_v2.stl`
- `motor_holder_so101_base_v1.stl`
- `motor_holder_so101_wrist_v1.stl`
- `moving_jaw_so101_v1.stl`
- `rotation_pitch_so101_v1.stl`
- `sts3215_03a_no_horn_v1.stl`
- `sts3215_03a_v1.stl`
- `under_arm_so101_v1.stl`
- `upper_arm_so101_v1.stl`
- `waveshare_mounting_plate_so101_v2.stl`
- `wrist_roll_follower_so101_v1.stl`
- `wrist_roll_pitch_so101_v2.stl`
- `moving_jaw_so101_gripper_part0_v1.stl`, `moving_jaw_so101_gripper_part1_v1.stl`
  and `wrist_roll_follower_so101_gripper_part0_v1.stl`: convex collision parts
  of the stock jaws

`../so101.xml` is derived from `robotstudio_so101/so101.xml` at the same
commit, and `../so101.urdf.xacro` from SO-ARM100's
`Simulation/SO101/so101_new_calib.urdf` at commit
`385e8d7c68e24945df6c60d9bd68837a4b7411ae`, also Apache License 2.0; each
file's header comment lists the changes.

## What was not taken

The wrist camera mount (`wrist_roll_follower_so101_camera_mount.stl`), the
whole-jaw gripper meshes the collision parts were cut from
(`*_gripper_v1.stl`), the example scenes and the rendered image.

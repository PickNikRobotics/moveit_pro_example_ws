# so101_sim

A standalone MuJoCo bench for the stock LeRobot SO-101 follower arm. The robot
description, MuJoCo model, planning and control configuration, waypoints and
Objectives all live in this package; it inherits nothing and depends on no
hardware driver. The only `ros2_control` hardware plugin is
`picknik_mujoco_ros/MujocoSystem`.

Run it:

```bash
moveit_pro run --config so101_sim
```

Then run **Stack Red Cube on Blue Cube**: it resets the bench, picks the red
cube with the SO-101 jaw and stacks it on the blue cube.

The physical arm is supported by the SO-101 vendor workspace,
[`moveit_pro_so-101_ws`](https://github.com/PickNikRobotics/moveit_pro_so-101_ws),
not by this package.

## What is here

| Path | What it is |
|---|---|
| `description/so101.urdf.xacro` | The stock arm and jaw, the bench, and the MuJoCo `ros2_control` block. Joint interfaces come from the MJCF actuators. |
| `description/so101.xml` | The MuJoCo arm: the same links as same-named bodies, STS3215 position servos with upstream's identified gains, damping, friction loss and armature, and the stock jaw's contact set. |
| `description/scene.xml` | The bench world: a bench, a red and a blue 30 mm cube, a scene camera on `/scene_camera/color`, and the `default` keyframe the sim starts and resets to. |
| `description/assets/` | The meshes, byte-identical to MuJoCo Menagerie's `robotstudio_so101`; see `NOTICE.md` there for the pinned source and license. |
| `config/` | SRDF, joint limits, IK and jog configuration, and the controllers. |
| `objectives/` | **Stack Red Cube on Blue Cube**, **Move SO101 to Waypoint**, **Teleoperate**, and the **Open Gripper**/**Close Gripper** overrides teleoperation looks up. |
| `waypoints/so101_waypoints.yaml` | Home, the two jaw poses, and the taught pick and place poses over the cubes' keyframe positions. |

## Contacts

The jaws never collide through their visual meshes: MuJoCo collides a mesh as
its convex hull, which would close the gap between the fingers. The stock
fixed and moving jaws carry Menagerie's contact set instead, boxes, capsules,
fingertip spheres and convex parts cut from the jaw meshes, with
elliptic-cone, `condim="6"` friction. The rest of the arm collides through
boxes. `test/test_scene_model.py` fails if a visual mesh is made collidable.

## The jaw is position-controlled

`gripper` is the sixth joint of `joint_trajectory_controller`, so the jaw moves
like any other joint and there is no gripper action controller. Closed on a
cube, the jaw stalls short of **Gripper Closed** and keeps squeezing at the
servo's 2.94 N m torque limit; that is the grasp. The controller therefore
does not check the gripper's path or goal tolerance.

## Tests

`test/test_scene_model.py` loads the MuJoCo bench and checks it against the
robot description: every body sits where the URDF places the same-named link,
the actuators match the URDF joints and limits, the keyframe matches the
model's DOF count, the camera has its optical-frame site, and the servos hold
the keyframe. It also drives the arm through the Stack Red Cube on Blue Cube
Objective's waypoints in physics and checks the red cube ends up on the blue
one, so a waypoint edit that breaks the pick fails here.

`test/test_config.py` loads the config the way `moveit_pro run` does, checks
that `picknik_mujoco_ros/MujocoSystem` is the only hardware plugin, and walks
the package dependency graph a build of `so101_sim` reaches, failing if it
contains the Feetech driver or `so101_base_config`.

# vla_sim

A MoveIt Pro MuJoCo simulation of a Kinova Gen3 arm stacking colored cubes on
command, driven by a vision-language-action policy. The `Stack Cubes with the
VLA Policy` objective runs the policy, which is served over HTTP by the
`inference_server` container built from [`docker/`](docker/), where the setup
and serving instructions live.

## In-process pi0.5 with RTC

In the Desktop App, open `Stack Cubes with the VLA Policy`, set `use_in_process_policy` to `true`, and set `model_bundle_manifest` to the absolute path of the exported pi0.5 bundle's `model.yaml` inside the Runtime. The loader accepts `~` and `$HOME` expansion. Use the bundle trained for this scene's joint and camera ordering and compiled for the Runtime's device and LibTorch version. The bundle and its weights are supplied separately.

`LoadPi05Policy` loads the bundle before motion and shares its handle with `ExecutePolicy`. RTC remains enabled, using the Objective's explicit guidance width. Leave `use_in_process_policy=false` to use `/get_action_chunk`. Stop and relaunch the Objective after changing either selection input. The other cube-stacking Objectives, apart from the GR00T one below, continue to use their service-backed handles.

## In-process GR00T N1.7 with RTC

`Stack Cubes with GR00T Until the Cube Poses Confirm` runs a GR00T N1.7 fine-tune in the Runtime through `LoadGr00tPolicy` and `ExecutePolicy`, with RTC on, and ends the run once the cube poses show the blue cube on the green one, as `Stack Cubes Until the Cube Poses Confirm` does. Set `model_bundle_manifest` to the absolute path of the exported bundle's `model.yaml` inside the Runtime. A GR00T N1.7 bundle accepts only the prompt it was exported for, so it must be exported for `stack the blue cube on the green cube`, with real-time chunking recorded, for this scene's joint and camera ordering. The bundle and its weights are supplied separately.

## Hardware requirements

An NVIDIA GPU is recommended. When one is present, MoveIt Pro makes it
available to the inference server automatically. The stack still runs without
one, but inference moves to the CPU, where the default pi0.5 checkpoint might
be too slow to run at all. A smaller model such as SmolVLA might be the better
fit there. AMD GPUs are not passed through yet, so those machines run inference
on the CPU as well.

## Collecting demonstrations

The same scene can record the demonstrations a replacement policy is trained on, with Trainer's recording Behaviors (`RecordEpisode`, `SaveEpisode`, `StopRecording`, `ConvertDataset`). `vla_sim_behaviors` adds two Behaviors for recording Objectives: `SendGripperCommand` sends a gripper goal and succeeds once it is dispatched, and `WaitForEpisodeStart` blocks until the active recording session has opened an episode.

Recording uses the `vla_sim` Training Config, which MoveIt Pro creates from the running robot the first time an Objective names it:

- Cameras: `/overview_camera/color`, `/scene_camera/color` and `/wrist_camera/color`, recorded as `observation.images.overview`, `.scene` and `.wrist` at 480x480.
- FPS: the slowest camera's measured rate. The cameras render at 10 fps; confirm the config's **Default FPS** is `10` before the first recording, since a dataset keeps the fps it was created with.
- `observation.state`: every joint in `/joint_states`, including the Robotiq linkage joints, so it is wider than the 8 joints the policy commands.
- `action`: `/joint_commands` from [`script/joint_command_bridge.py`](script/joint_command_bridge.py): `joint_1`..`joint_7` and `robotiq_85_left_knuckle_joint`.

The published cube-stacking dataset keeps only those 8 joints in `observation.state`. [`script/select_state_joints.py`](script/select_state_joints.py) writes a copy of a converted dataset whose state holds just the `action` joints, in `action` order, with `meta/info.json`, `meta/stats.json` and the per-episode statistics narrowed to match; videos are hard-linked, not re-encoded. Pass `--joints` to keep a different set. It refuses to overwrite an existing destination:

```bash
ros2 run vla_sim select_state_joints.py ~/.local/share/moveit_pro/trainer/recordings/<dataset>-lerobot ~/datasets/<dataset>-lerobot-8
```

To merge the copy with the published dataset through LeRobot's `aggregate_datasets`, add `--like <published-dataset-dir>`. LeRobot only merges datasets whose feature metadata is identical, and a converted dataset differs in two ways: Trainer adds `fps` to the per-frame index features, and its videos have no encoder `info` block. `--like` first checks that both datasets have the same fps, robot type, feature keys, and per-feature dtype, shape and names, and that every mp4 matches the reference's codec, pixel format, fps and resolution, which it reads with PyAV. It then takes the reference's feature metadata. Encoder settings are written as null because an mp4 does not record them. It also computes any quantile statistics (`q01`..`q99`) the reference has and the copy lacks, so the merged dataset keeps them. On any other difference it exits and names it.

For detailed documentation see: [MoveIt Pro Documentation](https://docs.picknik.ai/)

# MoveIt Pro Example Workspace

This workspace contains reference materials for using MoveIt Pro, including example robot configurations, simulated environments, and reusable behaviors. Most robot configurations are simulation-only, and hardware-only dependencies are intentionally excluded to reduce build time and avoid maintaining complex dependencies that the simulation examples do not use.

## Cloning

Install [Git LFS](https://git-lfs.com/) before cloning so robot meshes and scene assets are checked out correctly:

```bash
sudo apt install git-lfs
git lfs install
git clone <repo-url>
```

Robot descriptions and simulation assets are vendored under `src/external_dependencies`. Each vendored source has an `UPSTREAM.yaml` recording the upstream repository, the exact commit the files came from, which paths were retained, and which of them PickNik modified. The workspace has no Git submodules.

The `moveit_pro_sam2` package contains the SAM 2.1 perception models used by ML demonstration Objectives. Its ONNX files, about 869 MB, are stored in Git LFS and check out with the rest of the workspace. To skip them, clone with `git clone --config lfs.fetchexclude='src/moveit_pro_sam2/models/**' <repo-url>`. The SAM2 Objectives need the models; to fetch them later, run `git config --unset lfs.fetchexclude; git lfs pull` and rebuild `moveit_pro_sam2`. Before updating a clone that has the old `moveit_pro_sam2` submodule checked out, run `git submodule deinit src/moveit_pro_sam2`, or the checkout aborts. `deinit` empties that directory, including ignored files such as local build output, and refuses only on tracked changes or untracked files, so first copy out any local files you need from `src/moveit_pro_sam2`. A clone that had the old submodule keeps a second copy of the models in `.git/modules/src/moveit_pro_sam2`. Before you delete that directory to reclaim the space, publish or back up any local commits and stashes in it; deleting it cannot be undone.

The `moveit_pro_sam3` package is part of this repository but contains no model files. Its build downloads the SAM3 ONNX files; see `src/moveit_pro_sam3/README.md`.

## Nyx path-traced cameras

The MuJoCo configurations select their RGB camera renderer with `MOVEIT_PRO_CAMERA_RENDERER`:

- `opengl`, unset or empty: MuJoCo OpenGL on each camera's normal colour topic. This is the default.
- `nyx`: Nyx replaces MuJoCo colour on each camera's normal colour topic; MuJoCo still publishes depth and point clouds.
- `both`: MuJoCo publishes under `<camera>/opengl/*` and Nyx under `<camera>/nyx/*`, for side-by-side comparison. Nothing publishes on `<camera>/color` in this mode.

`so101_sim` is the exception: it renders its scene camera with MuJoCo OpenGL only and does not read `MOVEIT_PRO_CAMERA_RENDERER`.

Use an image provisioned with the Nyx runtime. Before launching a configuration in `nyx` or `both` mode, export its scene into `$USER_WS/.nyx_scenes/<config>`; re-export after any scene or asset change. For example, lab_sim uses:

```bash
ros2 run picknik_nyx_renderer nyx_export_scene \
    --mjcf "$(ros2 pkg prefix --share lab_sim)/description/scene.xml" \
    --out-dir "$USER_WS/.nyx_scenes/lab_sim"
```

This directory is gitignored. The configuration's `runtime.launch.xml` starts Nyx nodes only when the environment variable selects `nyx` or `both`.

## Robot Configs

- `april_tag_sim`
- `factory_sim`
- `grinding_sim`
- `hand_eye_calibration_sim`
- `hangar_sim`
- `kitchen_sim`
- `lab_sim`
- `lunar_sim`
- `market_sim`
- `rebot_bench_sim`
- `so101_sim`
- `vla_sim`
- `moveit_pro_kinova_configs/kinova_gen3_base_config`
- `moveit_pro_kinova_configs/kinova_sim`
- `moveit_pro_kinova_configs/space_satellite_sim`
- `moveit_pro_ur_configs/mock_sim`
- `moveit_pro_ur_configs/multi_arm_sim`
- `moveit_pro_ur_configs/picknik_ur_base_config`

`rebot_bench_sim` is a standalone MuJoCo configuration with local, driver-free description assets, planning config, waypoints and pick/stack Objectives. It does not include motor or camera drivers; see its [README](src/rebot_bench_sim/README.md).

`so101_sim` is a standalone MuJoCo bench for the stock LeRobot SO-101 arm, with local, driver-free description assets and a cube-stacking Objective; see its [README](src/so101_sim/README.md). The physical SO-101 and its Feetech driver are supported by [`moveit_pro_so-101_ws`](https://github.com/PickNikRobotics/moveit_pro_so-101_ws).

`dual_arm_sim` has been retired. Use [`market_sim`](src/market_sim/README.md) for the Mobile Duo simulation. The retired configuration and its demos remain available in Git history.

The hardware-only `kinova_gen3_site_config` and `picknik_ur_site_config` configurations are not included. They bring up physical Kinova and Universal Robots hardware, respectively, while the retained base and simulation configurations provide the descriptions and interfaces needed by this workspace.

## Updating vendored dependencies

Each `UPSTREAM.yaml` file under `src/external_dependencies` records the exact upstream commit and retained paths.

### Checking drift

Run `bin/vendored_dependency.py status` to see how many commits each pinned upstream branch has moved past its recorded commit. CI publishes the same table in the job summary of the `Validate workspace dependencies` job.

A source deliberately pinned off its branch head sets `drift_tracking: false` in `UPSTREAM.yaml` and records the reason in its `notes`. `status` still lists it, marked `(not tracked)`, but the weekly refresh skips it. Refresh such a source with `update <source> --to <commit>`, since `update` without `--to` moves the pin to the branch head.

### Refreshing a source

Refresh one source per PR, and build and run the configs that consume it before committing.

`bin/vendored_dependency.py update <source>` (optionally `--to <commit>`) re-vendors the retained paths at the new commit, carries over every local difference from the pinned commit (edits and pruned files alike) as a three-way merge, updates `commit:`, and then runs the manifest checks (`modified_paths` ledger and license policy). It refuses to start while the source directory has uncommitted, untracked, or ignored files, so the result can always be discarded with `git restore` and `git clean`. Conflicts are left as ordinary conflict markers to resolve by hand.

| Exit code | Result |
| --- | --- |
| 0 | The update passed. |
| 1 | An operational or input error, which may leave a partially rewritten source. Error output includes a discard command when a copy fails. |
| 2 | The tree and pin are rewritten, but conflicts or `UPSTREAM.yaml` ledger or policy errors need manual repair. |

The same refresh without the script:

1. Fetch upstream at the new commit.
2. Copy the retained paths in, preserving the license files.
3. Reapply the documented pruning and local edits.
4. Update `commit:` in `UPSTREAM.yaml`.
5. Validate every config that consumes the package.

### Weekly refresh PRs

Every Sunday CI runs `update` for each drifted source and opens or updates a draft PR per source on the `vendored-refresh/<source>` branch. An update that stops on conflicts or a needed `UPSTREAM.yaml` edit still opens its PR, with the conflict markers and the update output, for a person to finish. An operational failure fails the job with its step log and opens no PR, even if it changed files.

A refresh PR builds upstream code nobody has read yet, so pull-request CI does not run `integration-test`, which holds CI secrets, while the PR is a draft, and `Build Status` fails with `awaiting review`. To review a refresh PR:

1. Read the upstream diff.
2. Mark the PR ready for review. The `Vendored refresh review` workflow pushes an empty commit that runs the integration tests.

A later weekly refresh that brings new upstream code returns a ready PR to draft before it pushes.

If the PR is ready but `Build Status` still says `awaiting review`, convert it to draft and mark it ready again. Re-running CI or the failed `Run integration tests after review` job replays the old event and does not recover.

> [!WARNING]
> The hold covers `pull_request` events only. A `repository_dispatch` whose `base_branch` names a `vendored-refresh/` branch, or a `workflow_dispatch` run on that branch, still runs `integration-test` before review. Both triggers need repository write access, so do not dispatch CI against an unreviewed refresh branch.

Validate the refreshed source before committing:

```bash
python3 bin/validate_workspace_dependencies.py                    # offline structural checks
python3 bin/validate_workspace_dependencies.py --verify-upstream  # compare against pinned upstream commits
```

The PR dependency-policy gate runs `--verify-upstream` to compare re-vendored files with their pinned upstream commits. It requires network access and catches bad re-vendors before refresh PRs can merge. Upstream drift reporting remains non-blocking: it reports whether newer upstream commits exist, rather than validating the recorded snapshot. Git LFS checkout and object integrity checks also gate the PR.

Integration report comments always link to the run's artifacts and logs. A successful report push also adds an explicitly unverified Pages link: the push confirms the report reached `gh-pages`, not that GitHub Pages is serving it. Report publication and cleanup share a repository-wide writer lock.

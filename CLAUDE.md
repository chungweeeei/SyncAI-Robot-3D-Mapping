# CLAUDE.md

The ROS 2 package `syncai_mapping` (C++17, `rclcpp`), the SyncAI mapping back end: the pose graph
and its post-save map cleaning. C++ rather than rclrs because GTSAM and PCL are far more mature
there. Three executables:

- `pgo_node`: pose graph over `syncai_pointlio`'s odometry and dense body clouds. Keyframes, loop
  closure (small_gicp + `PlanarLoopFactor`), GTSAM iSAM2, the `map -> <robot_id>/pointlio_odom`
  TF, and the `start_mapping` / `resume_mapping` / `save_maps` / `reset_mapping` services plus
  `mapping_status`. `resume_mapping` loads a saved map (`pgos/map_reader`), finds the robot in it
  (`pgos/session_aligner`: near the caller's hint, else near the pose `syncai_localizer` last
  saved on that map, `pgos/last_pose_file`, else by searching) and maps on in its frame, with the saved keyframes held as constants
  (`PoseGraphOptimizer::loadPrior`): nothing may ever write a loaded keyframe's pose, because
  waypoints, `keepout.json` and `octomap_edits.json` live in that frame. A resumed run is saved
  to another directory, with `sessions.json` beside `poses.txt` naming where each run begins.
- `clean_map` (`dynamic_removal/`): the detached post-save job `pgo_node` spawns; it ray-casts
  the saved patches and rewrites `map.pcd` without people and one-off returns (a resumed map run
  by run, from `sessions.json`, so that what arrived between two runs is not taken for a
  person). With
  `map_clean_octomap` (default off) it also writes `octomap.bt` (free + occupied, built in the
  same misses pass; never-seen space is unknown, removed voxels are free only if a ray passed
  through them, hit floor-band voxels stay occupied against grazing rays, and enclosed gaps in the floor within
  `map_clean_floor_fill_radius` of the path are closed) for the 3D global paths of `syncai_global_planner`'s `Octo3D`. Its outputs
  are `map.pcd`, `octomap.bt` and `map_clean.recipe.json`; the 2D map is made from `map.pcd`
  downstream, so the tree must never fail the clean (out of memory drops it, `map.pcd` still
  goes). For a map saved with camera frames (`images/` + `images.json`, which `pgo_node` keeps
  one of per keyframe when `image_topic` is set; `pgos/keyframe_images.*`) the map pass also
  writes `map_rgb.pcd`, `map.pcd`'s points coloured (`dynamic_removal/colorize.*`, the only
  place OpenCV is used), under the same rule: colour never fails the clean.
  **A cleaning parameter is one field of `dynamic_removal::Params` and one row of `kParamFields`**
  (`dynamic_removal/remover.hpp`): the ROS parameter `map_clean_<key>`, the `--<key>` option, the
  command line `pgo_node` spawns the clean with and the sidecar's `params` all come from that
  table (`param_text.hpp`, `recipe.cpp`). Add the row, then the value in
  `params/mapping_params.yaml` and the README's table; `Measurements` has the same in
  `kMeasurementFields`. The robot's body (`min_range`, `lidar_height`, `track_clear_height`) has
  no default anywhere: a model's `params/models/<robot_model>.yaml` sets it, and a hand run
  takes it from the map's own sidecar.
- `apply_octomap_edits` (`dynamic_removal/edits.*`): run by hand after the console's ground
  editor saved `octomap_edits.json` (absolute OcTree keys of the voxels an operator marked as
  floor, one per column). Sets each occupied and the `body_clearance` above it observed-free,
  always starting from `octomap.raw.bt` (the clean's tree, copied there on the first apply, so
  a rerun is idempotent and an erased patch really goes). A save and a new tree delete the
  copy; the record stays, like `keepout.json`. The planner reads the tree at start, so a
  patched map needs its session restarted.

Each executable's `main` is a thin entry point in `src/apps/<executable>.cpp`; the logic lives in
the libraries, which the tests link. `pgo_node` is `pgo_node_impl.cpp` (the ROS shell: parameters,
intake, the run's state machine, the services) over three ROS-free parts: `pgos/` (the pose
graph, in `namespace syncai_mapping`), `map_cloud_handoff.*` (the "map so far" files and their
notice) and `map_clean_launcher.*` (the `clean_map` processes it spawns). `dynamic_removal/` is
the cleaning itself; `remover.cpp`'s `Clean` runs it pass by pass.

`README.md` is the authoritative behaviour reference (the run lifecycle, threading, loop
verification, cleaning `map.pcd`, gotchas). Read the relevant section before changing behaviour.

**The external interface is a cross-repo contract**: the package name `syncai_mapping`, executable
names, node names / namespaces, topics, services (typed by `syncai_common`), parameters and the
`/dev/shm/syncai_pgo/<robot_id>` hand-off are used by SyncAI-Robot-Workspace's session specs and
by the backend. Do not rename any of them casually.

`README.md` introduces this repo only: no migration notes, no history of how the Workspace copy
differed, and no Dev Container setup (that lives here, under "Build and test"). Keep it short.

**The repo root is the package itself** (`package.xml` and `CMakeLists.txt` are at the root), meant
to be vcs-imported into the Workspace as `src/syncai_mapping`. `.devcontainer/` and
`dependencies.repos` are only for developing this repo on its own.

## Build and test

Everything runs in the Dev Container `syncai-robot-3d-mapping` (VS Code Reopen in Container, or
`devcontainer up --workspace-folder .`). `/workspace` is the named volume
`syncai-robot-3d-mapping_workspace`, this repo is mounted at `/workspace/src/syncai_mapping`, and
`postCreateCommand` vcs-imports `dependencies.repos` (`syncai_common`, `small_gicp`) next to it.
The host has no ROS, GTSAM or PCL: nothing compiles there.

```bash
docker exec syncai-robot-3d-mapping bash -lc 'cd /workspace && colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON'
docker exec syncai-robot-3d-mapping bash -lc 'cd /workspace && colcon test --packages-select syncai_mapping && colcon test-result --test-result-base build/syncai_mapping --verbose'
```

- If `syncai_common` / `small_gicp` are missing (a fresh volume):
  `cd /workspace && vcs import --skip-existing < src/syncai_mapping/dependencies.repos`.
- CI (`.github/workflows/ci.yml`) runs a clang-format 14 check on an ubuntu-22.04 runner and
  `.github/scripts/ci.sh` (vcs import, colcon build, colcon test with ament_lint_auto) inside the
  image built from `.devcontainer/Dockerfile`. Keep the script and this list in step.
- Stop a test node with `pkill -x pgo_node` (not `-f`, which also kills the `docker exec` shell).

## Dependencies

- **GTSAM 4.2.0 is source-built into `/usr/local`** by the Dockerfile with the same flags as the
  Workspace image (system Eigen, no march-native, TBB on, shared). Keep them in step with the
  Workspace: a GTSAM built with its bundled Eigen or `-march=native` causes Eigen-alignment crashes
  when mixed with PCL. It has no `<depend>` in `package.xml` on purpose.
- PCL, Eigen, OctoMap, nlohmann/json and OpenCV come from apt (`ros-humble-pcl-ros`,
  `libeigen3-dev`, `ros-humble-octomap`, `nlohmann-json3-dev`, `libopencv-dev`; of OpenCV only
  `core` + `imgcodecs`, to decode a keyframe's JPEG). All JSON this package writes (the
  `map_cloud_file` notice, `map_clean.recipe.json`, `sessions.json`, `images.json`) goes through
  `nlohmann::ordered_json`; do not hand-format JSON again.
- `syncai_common` and `small_gicp` are colcon packages from `dependencies.repos`; keep those pins in
  step with the Workspace's `dependencies.repos` / `third-party.repos`.

## Real-robot safety

The dev container uses the host network and `ROS_DOMAIN_ID=2`. `pgo_node`'s `start_mapping` /
`resume_mapping` / `reset_mapping` call `syncai_pointlio`'s `ResetLIO`, and it broadcasts the `map` TF. When replaying
bags or testing, `export ROS_DOMAIN_ID=77` so nothing reaches a real robot's graph.

## Conventions

- Everything is written in English (code, comments, logs, docs). Log messages carry a `[Module]`
  prefix (e.g. `[PGONode]`, `[saveMapsCB]`).
- Formatting follows `.clang-format` (ROS 2 / Google based, copied from SyncAI-Robot-Workspace).
- `pgos/` is upstream-derived (FASTLIO2_ROS2 lineage) and MIT-licensed (`LICENSE`).
- Commits use Conventional Commits (`.github/prompt/copilot-commit-message-instructions.md`), in
  English.

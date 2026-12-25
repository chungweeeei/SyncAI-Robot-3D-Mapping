# SyncAI-Robot-3D-Mapping

The ROS 2 package **`syncai_mapping`** (C++17, `rclcpp`): SyncAI's mapping back end. The repo root
is the package itself, pulled into SyncAI-Robot-Workspace with vcstool as `src/syncai_mapping`.

It has three executables:

- **`pgo_node`**: a pose graph over `syncai_pointlio`'s odometry and dense body clouds. It picks
  keyframes, closes loops (small_gicp GICP + GTSAM iSAM2), broadcasts the
  `map → <robot_id>/pointlio_odom` correction, streams the "map so far" to the operator console,
  and serves `start_mapping`, `resume_mapping`, `save_maps` and `reset_mapping`. It runs only in
  the mapping session; in navigation `syncai_localizer` owns the same TF.
- **`clean_map`**: the detached job `pgo_node` starts after a save. It rewrites `map.pcd` without
  people and one-off returns and, when the save asks for it, writes `octomap.bt`, the tree
  `syncai_global_planner`'s `Octo3D` plans on.
- **`apply_octomap_edits`**: run by hand, puts the ground an operator painted in the console into
  `octomap.bt`.

```
   syncai_pointlio            /<id>/pointlio/{body_cloud_dense, lio_odom}
        │                           │  (ApproximateTime sync)
        │ reset ◄────── ResetLIO ───┤
        │                           ▼
        │                       pgo_node                  /<id>/pgo/…
        │             keyframes · loop closure · iSAM2
        │             TF  map ──► <id>/pointlio_odom
        │                ┌──────────┼──────────────┬────────────────┬──────────────┐
        │                ▼          ▼              ▼                ▼              ▼
        │          map_cloud   map_cloud_file  save_maps      start_mapping   mapping_status
        │          (rviz)      JSON notice ──► map/<name>/    resume_mapping  IDLE / MAPPING /
        │                      /dev/shm/…      (ends the run) reset_mapping   RESETTING
        │                      (backend preview)    │   ▲
        │                                           ▼   └── resume_mapping reads poses.txt + patches/
        │                                       clean_map ──► map.pcd (cleaned), [octomap.bt]
```

| Source | What |
|---|---|
| `src/apps/` | one entry point per executable, named after it |
| `src/pgo_node_impl.cpp` | the ROS node: parameters, intake, the run's state machine, the services |
| `src/pgos/` | the pose graph, map reading / writing and the resume's alignment (upstream-derived, no ROS) |
| `src/map_cloud_handoff.cpp`, `src/map_clean_launcher.cpp` | the node's live-map files and its `clean_map` processes (no ROS) |
| `src/dynamic_removal/` | the map cleaning, its status file and the ground patches |

Paths below such as `~/robot_ws`, `config/system.ini` and `map/<name>` refer to the robot's
SyncAI-Robot-Workspace deployment.

## Inputs

| Topic | Type | Use |
|---|---|---|
| `/<robot_id>/pointlio/body_cloud_dense` | `sensor_msgs/PointCloud2` | the keyframe scan, body frame (x / y / z / intensity) |
| `/<robot_id>/pointlio/lio_odom` | `nav_msgs/Odometry` | the keyframe pose in `<robot_id>/pointlio_odom` |

These names, the LIO reset client `/<robot_id>/pointlio/reset` and the frames are **not
parameters**. The node derives them from its own namespace (`/<robot_id>/pgo`), so it must run
there. It logs the resolved names at startup.

The two topics are paired by an `ApproximateTime` synchroniser. Only the newest pair is kept, and a
50 ms timer takes it: under load whole frames are skipped rather than queued. While the node is
idle, pairs are dropped and an identity `map → local_frame` is broadcast so the console's live scan
stays visible.

## Outputs

All under `/<robot_id>/pgo/` except the TF.

| Output | Type | Notes |
|---|---|---|
| TF `map → <robot_id>/pointlio_odom` | | the loop-closure correction, on every pair |
| `map_cloud` | `PointCloud2` | the "map so far" for rviz |
| `map_cloud_file` | `std_msgs/String`, reliable + transient local | JSON notice naming the same map as a PCD file; what the backend reads |
| `loop_markers` | `MarkerArray` | loop nodes and edges for rviz |
| `mapping_status` | `syncai_common/msg/MappingStatus`, reliable + transient local | `IDLE` / `MAPPING` / `RESETTING` plus keyframe and loop counts |
| `start_mapping` | `syncai_common/srv/StartMapping` | begin a run |
| `resume_mapping` | `syncai_common/srv/ResumeMapping` | begin a run on top of a saved map (see Resuming a saved map) |
| `save_maps` | `syncai_common/srv/SaveMaps` | write the map and end the run |
| `reset_mapping` | `syncai_common/srv/ResetMapping` | discard the run and start over |

Both map outputs are published only when someone subscribes, after a new keyframe, and at most
every `map_cloud_pub_period` (3 s). They are a preview: each keyframe is voxelised to
`map_cloud_resolution` once, at insertion (a resumed map's when it is loaded), and the merge
stacks those copies, so it never holds a second dense copy of the run. A resumed map appears with
the run's first keyframe, a scan after `resume_mapping` returns.

### Map-cloud file hand-off

A large map is 16–45 MB, too big to deliver reliably over DDS on `lo`. So the node writes it as a
binary PCD to `<map_cloud_dir>/map_cloud_<seq>.pcd` (keeping the newest two) and publishes a small
notice:

```json
{"seq":12,"path":"/dev/shm/syncai_pgo/robot01/map_cloud_12.pcd","points":1830412,"prior_path":"","prior_points":0,"frame_id":"map","stamp":{"sec":1727,"nanosec":0}}
```

- `map_cloud_dir` is `/dev/shm/syncai_pgo/<robot_id>`. The backend can read it only if **both
  compose services run with `ipc: host`**.
- Subscribe transient local, or a restarted backend misses the latest notice.
- **A resumed run comes in two files.** `prior_path` names the saved map, merged once into
  `map_cloud_prior_<seq>.pcd` (its keyframes are frozen, so it never changes during the run), and
  `path` holds only what this run added. The console draws the two apart, so the operator sees
  what the run has covered and a resume that landed off the saved map shows as a wall drawn twice.
  Every notice of the run names the same `prior_path`: read it once. It is `""` for a run begun
  empty. rviz's `map_cloud` stays the whole map.
- Start, resume, reset and a successful save publish an empty map (`"points":0,"path":""`, and no
  `prior_path`). Consumers must clear their view on it.
- If the directory cannot be created, only the file output is disabled; the node keeps running.

### `save_maps`

`file_path` must be an existing directory. `octomap` says whether this save's clean also builds
`octomap.bt`: `OCTOMAP_ON`, `OCTOMAP_OFF`, or `OCTOMAP_DEFAULT` (0) for `map_clean_octomap`. The
node writes:

| File | Content |
|---|---|
| `map.pcd` | all keyframes in their corrected global poses, binary, not voxel-filtered; later replaced by `clean_map`'s output. Written through `map.pcd.save.tmp`, so a failed save leaves the previous file whole |
| `patches/<i>.pcd` | (with `save_patches`) one body-frame cloud per keyframe |
| `poses.txt` | (with `save_patches`) `<i>.pcd tx ty tz qw qx qy qz` per keyframe |
| `sessions.json` | (with `save_patches`, a resumed run only) where each mapping run begins in `poses.txt`: `{"version": 1, "sessions": [{"first": 0, "count": 812}, {"first": 812, "count": 240}]}`. A single run has none |
| `map_clean.recipe.json` | (with `save_patches` and `map_clean_enabled`) the cleaning status |
| `octomap.bt` | written later by `clean_map`, when asked for; a save with patches deletes the previous one |
| `octomap_edits.json` | not written: the console's ground patches (see Ground patches); a save leaves it |
| `octomap.raw.bt` | not written: `apply_octomap_edits`'s copy of the tree before patching; a save or a new tree deletes it |

No file names the map or holds an absolute path, so a map directory can be renamed freely.

**Rows of `poses.txt` are consecutive steps of one walk only within a session.** After a resume
the saved keyframes come first and the new run's follow in one sequence. `sessions.json` is the
boundary, and a reader that walks the track must break at it, as the planner's stair links do.

**A resumed run is saved as another map.** `save_maps` into the directory it was resumed from is
refused: the save empties `patches/` before it writes, and those are the only copy of the saved
map.

**A successful save ends the run**: the node frees the keyframes, publishes the empty map and goes
`IDLE`. A failed save changes nothing. Keyframes live only in RAM, so anything not saved before
the process exits or a reset is lost.

### Cleaning map.pcd

After a save with patches, `pgo_node` spawns `clean_map` on the saved directory. It ray-casts every
keyframe through 0.1 m voxels, counting for each voxel how many keyframes **hit** it (H) and how
many **passed through** it (M), and rewrites `map.pcd` without two classes of points:

| Class | Rule | Catches |
|---|---|---|
| dynamic | `M >= dynamic_min_miss` (3) and `M >= dynamic_miss_ratio × H` (2.0), between floor + `floor_band_dynamic` (0.1) and floor + `dynamic_max_height` | people, their feet included |
| sparse | `H < sparse_min_hits` (2), outside the floor band | smear, edge returns, reflections |
| on the path | `M >= dynamic_min_miss` (3), within `track_clear_radius` (0.2) of the level track, between floor + `floor_band` and floor + `track_clear_height` | someone who stood on the path for many scans, a door shut on another pass |

- **Offline on purpose.** A person shows up only once a later scan sees through them, and the
  judgement needs the final loop-closed poses. Until the clean finishes, `map.pcd` is the raw save.
- **Input is `patches/` + `poses.txt`**, not `map.pcd`, because rays need each scan's origin. No
  patches, no clean. `patches/` stay raw, so a rerun is idempotent.
- **The floor** under a voxel is a nearby keyframe's (`lidar_height` below it, within
  `floor_radius`), on the highest level at or below the voxel. The floor band is exempt from the
  sparse rule, since the floor is sampled thinly; the dynamic rule starts already
  `floor_band_dynamic` above the floor, so feet are judged.
- **Only points within `max_range` are judged**; farther ones are kept. A larger value removes real
  structure: far returns are sparse and long rays error-prone.
- **Rays stop at the floor** (`clip_below_floor`), so reflections under a glossy floor do not carve
  away voxels below it.
- **The robot's own path** (`track_clear_radius`, `track_clear_height`). The ratio cannot take
  someone who stood still for about as many scans as saw through them. On dp_1125 that was the
  operator at a stair foot the robot had just left, and the planner found the stair cut off from
  its floor. But where the robot walked nothing stood for good, so near its track a voxel seen
  through `dynamic_min_miss` times goes however often it was hit. Only level stretches count: on
  stairs a keyframe's floor is not the tread under the body. Something the robot pushed aside or
  stepped over within the radius goes too.
- **A resumed map is judged run by run where its runs disagree** (`sessions.json`). Over all
  keyframes alike, something that arrived between two runs looks like a person: hit by the new
  run's few scans, seen through by every old one. So a dynamic voxel is **kept when it stands from
  some later run on**: over that run and the ones after it, at least `sparse_min_hits` hits and not
  dynamic. Something that left is still removed. Limits: a person who stood still for every scan a
  later run took of a place stays, and a height error between the runs above `floor_band_dynamic`
  puts one run's floor in the other's dynamic band. A `sessions.json` that does not fit
  `poses.txt` is ignored (`sessions_warning`).
- **Process model.** A detached child process (own session, `nice`), so it survives a mode switch,
  and the OOM killer picks it before `pgo_node`. One clean runs per host (a `flock` on
  `/dev/shm/syncai_pgo/clean_map.lock`). A new save into the same directory stops the old clean.

`test/test_map_clean.cpp` runs these rules on a generated room.

**`octomap.bt`** is the same scans in an `OcTree` at `voxel_size`, holding free space as well as
occupied, since a planner must tell observed-free from never-seen (no node, **unknown**).

- A removed voxel is free if a ray passed through it (where a person stood) and unknown if none did
  (a reflection outside a window).
- **A hit floor voxel stays occupied**: the grazing rays to far floor points otherwise carve the
  near floor free. On dp1f_1008_2_v2, 31 % of the floor columns under the path were occupied
  without this, 96 % with it.
- **Floor fill** (`floor_fill_radius`): the floor 1–3 m from the path still has gaps, in the
  shadows of shelves and walls. In the tree, not in `map.pcd`, a column near the path gets floor at
  the height of the floor beside it when it is **enclosed** (floor or an obstacle within 0.6 m on
  both sides), open above and with nothing hit up to 1 m below (a stair down). Grown outward
  instead, it ran through doors and glass fronts. A pit wider than 1.2 m stays a hole; a narrower
  one that no ray looked into is not caught.
- A tree that runs out of memory is dropped and `map.pcd` is still cleaned. It about doubles the
  clean's peak memory.

**Status** is `map_clean.recipe.json`: `converting` → `ok` / `failed`, with `started_at`,
`finished_at`, the `params` used and, on `ok`, the `measurements` (`Measurements` in
`dynamic_removal/remover.hpp` lists them; `octomap_written` says whether the tree came with it and
`octomap_error` why not). A hard kill leaves it at `converting` with the raw map. **A 2D map made
while it says `converting` came from the raw map**; redo it once it reads `ok`.

While it runs, `converting` also carries `"progress": {"stage": "misses", "fraction": 0.42}`,
rewritten at most once a second; `fraction` is of the whole clean and never 1. There is none while
the clean waits for the host's lock. The stages' shares (`overallFraction` in `recipe.cpp`) are
rough, so the bar runs unevenly.

Run by hand to re-clean any save with `patches/` + `poses.txt`; with `--octomap 1` this also
builds an `octomap.bt` for an older save. A bare `map.pcd` cannot be converted: without scan
origins there is no free space.

**A hand run starts from the map's own parameters**, the `params` in its `map_clean.recipe.json`,
with the command line's options laid over them; that includes the save's `octomap` choice. The
robot's body (`--min-range`, `--lidar-height`, `--track-clear-height`) has no default: when the
sidecar does not have it either, it must be given, or the tool exits 1.

```bash
ros2 run syncai_mapping clean_map map/<name>
ros2 run syncai_mapping clean_map map/<name> --lock none --dynamic-min-miss 0   # sparse rule only
ros2 run syncai_mapping clean_map map/<name> --octomap 1                        # also octomap.bt
# Each value not given: the sidecar's, else the one shown. <m> = the robot's body, no default.
#   --voxel-size 0.1 --max-range 20 --min-range <m> --lidar-height <m> --floor-band 0.25
#   --floor-band-dynamic 0.1 --dynamic-max-height 2.0 --floor-radius 10 --sparse-min-hits 2
#   --dynamic-miss-ratio 2.0 --dynamic-min-miss 3 --track-clear-radius 0.2
#   --track-clear-height <m> --clip-below-floor 1 --octomap 0 --floor-fill-radius 3 --nice 0
#   --lock /dev/shm/syncai_pgo/clean_map.lock|none --started-at <ISO-8601>
# exit 0 ok · 1 usage · 2 no poses.txt / readable patch · 3 failed · 4 interrupted
cat map/<name>/map_clean.recipe.json
```

### Ground patches

A floor no ray looked into stays unknown, and the planner refuses it. An operator who knows it is
floor paints it in the console's ground editor, which the backend records as
`map/<name>/octomap_edits.json`: absolute OcTree keys of the voxels to make floor, one per xy
column, with the resolution they were painted on. `apply_octomap_edits` puts them in the tree:

```bash
ros2 run syncai_mapping apply_octomap_edits map/<name>            # [--clearance <m>] [--edits octomap_edits.json]
# exit 0 ok · 1 usage · 2 no octomap.bt / no record / unreadable record · 3 failed
```

- Each key becomes an occupied voxel, and the `clearance` above it is marked observed-free, which
  the planner needs over a floor. A voxel already occupied in that band is left.
- **The clearance is the planner's `body_clearance` for the robot** (0.6 m on a G23, 0.8 m on an
  M20). Not given, it is the `track_clear_height` in the map's `map_clean.recipe.json`, which is the
  same value; without one the tool exits 1 and asks for `--clearance`.
- **It starts from `octomap.raw.bt` every time**, the clean's tree, copied there by the first
  apply. So a patch erased in the console really goes, and a rerun is idempotent. A new save and a
  new tree delete the copy.
- `octomap_edits.json` stays through a save, like `keepout.json`, but its keys are in the old map's
  frame: after a new mapping run into the same directory it must be redrawn. A resumed map keeps
  the saved map's frame, so there a copied record still fits.
- The record's `res` must be the tree's (exit 2 otherwise).
- The planner reads the tree at start and on `planner_server/Octo3D/load_map`, so call that (or
  restart the navigation session) after patching. A re-clean writes a fresh tree without the
  patches: apply them again.

`test/test_octomap_edits.cpp` covers reading the record and these rules on small synthetic trees.

### Run lifecycle

The node starts `IDLE` (or `MAPPING` with `start_on_launch`) and reports its state on
`mapping_status`.

| State | Event | Next |
|---|---|---|
| `IDLE` | `start_mapping` | `RESETTING` → `MAPPING` |
| `IDLE` | `resume_mapping` | `RESETTING` → `MAPPING` with a saved map loaded, or back to `IDLE` |
| `IDLE` | `reset_mapping` / `save_maps` | refused |
| `MAPPING` | `reset_mapping` | `RESETTING` → `MAPPING` |
| `MAPPING` | `start_mapping` / `resume_mapping` | refused ("already mapping") |
| `MAPPING` | `save_maps` succeeds / fails | `IDLE` / `MAPPING` |
| `RESETTING` | anything | pairs dropped (a resume keeps its alignment scans), services refused |

Start and reset share one sequence:

1. **Pause**: check the precondition and switch to `RESETTING`, so no pair reaches the graph.
2. **Reset pointlio** (`reset_lio: true`): call `ResetLIO` and wait up to 5 s. On failure, nothing
   has changed yet and the call returns an error.
3. **Rebuild**: replace the pose graph with a fresh one, publish the empty map, switch to
   `MAPPING`.
4. **Resume**: drop pairs stamped at or before pointlio's last old odometry, so the old run's tail
   cannot leak in.

**The robot must stand still** for start and reset: pointlio re-runs its gravity-aligning IMU
initialisation, and doing that in motion tilts the whole map without any error. Nothing enforces
this, so the service responses say it. `reset_lio: false` resets only the graph, for bag replay.

### Resuming a saved map

`resume_mapping` loads a map saved with `save_patches` and keeps mapping in its frame: for a map
that is missing a room, without mapping the rest again. It reads `poses.txt` + `patches/` (not
`map.pcd`, which the clean has rewritten and which has no scan origins) and blocks for all of the
following, tens of seconds on a large map:

1. **Load** the saved keyframes, still `IDLE`. A directory that is not a whole map (no
   `poses.txt`, a bad row, a missing patch) is refused here, with nothing touched.
2. **Pause and reset pointlio**, as a start does.
3. **Collect scans**: skip `resume_align_skip_scans` pairs after the reset, accumulate the next
   `resume_align_scans` through their odometry poses.
4. **Align**: find the `map ← odom` transform (`pgos/session_aligner`). Nothing can seed pointlio
   with a pose, so the node solves it. With a hint in the request, candidates are the hint and
   the saved keyframe positions within `resume_hint_radius_m`, over yaws within
   `resume_hint_yaw_deg`; without one, every saved keyframe position (thinned to
   `resume_candidate_spacing_m`) over a full yaw sweep. Each is scored cheaply, the best
   `resume_max_registrations` distinct ones are registered coarse to fine against the saved
   keyframes within `resume_target_radius_m` of them, and the best that passes its gates wins.
   **Without a hint, the pose the nav session's localizer last saved is tried first** (see
   below).
5. **Run**: `MAPPING`, the saved keyframes at indices `[0, P)` and the run's own after them.

A failure of 2-4 leaves the node `IDLE` with nothing loaded. After step 2 pointlio has been reset
all the same, which is harmless while idle.

- **The saved keyframes are frozen**: never given to iSAM2, never written. The map frame is the
  saved map's, bit for bit, so waypoints, `keepout.json` and `octomap_edits.json` stay valid. The
  price is that the saved map's own drift is not corrected; the new run is pulled onto it.
- **What ties the run to them**: its first keyframe is held where the alignment put it
  (`resume_anchor_*`), and a loop against a saved keyframe holds the new one to it
  (`PlanarAnchorFactor`). See Loop verification for how such loops are searched.
- **The run takes the saved map's up.** Each run levels itself by its own static IMU
  initialisation, and two of those do not agree: on robot01 two runs begun 85° apart in heading
  were 0.76° apart. So the alignment keeps the registration's roll / pitch (reported as
  `tilt_residual_deg`), and every new keyframe is held to the saved map's up. Without that the new
  run leaned by 1 cm a metre. Above `resume_max_tilt_deg` the resume is refused: that much is a
  registration gone wrong.
- **Height is otherwise pointlio's**: loops are planar. Every loop against a saved keyframe logs its
  `registered dz`; `resume_loop_z_sigma_m > 0` makes it also hold the height. It is off, because on
  the replay the dz scattered (about 1.5 cm) by as much as it would correct.
- **Without a hint, the localizer's last pose comes first.** `syncai_localizer` saves its last
  trusted pose during navigation to `config/state/<robot_id>/last_pose.json`, so after "navigate on
  the map, switch to mapping, resume" the caller needs no pose. It is used only when the file is
  for the map being resumed, and the robot must register within `resume_last_pose_radius_m` /
  `resume_last_pose_yaw_deg` of it. A stale file does not fail the call: **the whole map is
  searched instead**. One risk: a stale pose within a metre of a place that looks like the robot's
  registers there. `resume_use_last_pose: false` always searches.
- **A place that looks like another one is refused, not guessed** (global search only): a second
  passing registration elsewhere, scoring within `resume_ambiguity_ratio` of the best. A hint
  settles it. A caller's hint that does not register fails the call and is never retried as a
  global search.
- **`reset_mapping` during a resumed run starts a new, empty map**; it does not go back to the
  start of the resume. `dropped_key_poses` counts the run's own keyframes.

`test/test_resume_mapping.cpp` (the frozen keyframes, the loops against them, the factors) and
`test/test_session_aligner.cpp` (hint, a measured hint and a stale one, global search, look-alike
place, tilt) run on the synthetic hall; `test/test_map_reader.cpp` covers the directory round
trip and `test/test_last_pose_file.cpp` the localizer's file.

### Threading

`src/apps/pgo_node.cpp` runs a 4-thread `MultiThreadedExecutor`:

- the default group: the timer, both subscriptions, the status timer and `save_maps`, serialised;
- a second group: `start_mapping`, `resume_mapping` and `reset_mapping`, which block on the
  `ResetLIO` call (the resume also on its load, scans and alignment);
- a third group: the `ResetLIO` client, so its response arrives while the caller waits;
- a fourth, only with `PGO_AHRS_TOPIC` (see Experiments): that subscription.

`m_pgo_mutex` guards the pose graph. The timer and `save_maps` hold it for their whole body; start,
resume and reset only around the pause and the rebuild, **never while waiting** on pointlio or on
the scans, which the timer's own thread delivers. The map merge runs on its own thread from a copy
of the keyframes.

## Parameters

From `params/mapping_params.yaml` (keyed `/**/pgo_node:`), then the robot model's
`params/models/<robot_model>.yaml` and, for some lidars, a source file, under the same key. Read
once at startup; `ros2 param set` has no effect. A missing or misspelt key falls back to the
default silently, except the three below that have none.

**Per model.** The launch reads `[system] robot_model` from the system INI (`g23` when absent) and
refuses a model with no file. The keys that are the robot's body, `map_clean_min_range`,
`map_clean_lidar_height` and `map_clean_track_clear_height`, are in the model files only and have
**no default in the node**, which refuses to start without one: another robot's value would clean
every map around the wrong floor and look healthy. `map_clean_lidar_height` must equal the lidar
height the Workspace's nav params carry for the same model. A new file needs a colcon build before
a launch sees it.

**Per lidar source.** `[sensor.lidar] source` in the INI says which lidar the robot carries.
`mid360`, `mid360s` and `robosense` are the models' own lidars and add nothing; for any other the
launch also loads `params/models/<robot_model>/<source>.yaml` after the model's file, and refuses
to start without it. The M20's `seyond` (its two Seyond lidars, with seyond1's IMU as Point-LIO's
body frame) sets `map_clean_lidar_height`.

| Parameter | Default | Notes |
|---|---|---|
| `map_cloud_dir` | `/dev/shm/syncai_pgo` | the launch appends `/<robot_id>` |
| `start_on_launch` | `false` | start `MAPPING` without a `start_mapping` call (bag replay) |
| `keyframe_delta_deg` / `keyframe_delta_m` | `10.0` / `0.5` | a new keyframe every 10° or 0.5 m |
| `loop_search_radius` | `1.0` | m, radius for loop candidates |
| `loop_time_tresh` | `60.0` | s, minimum age of a candidate |
| `loop_score_tresh` | `0.15` | mean squared distance (m²) over the overlap above this is rejected |
| `loop_search_period` | `5.0` | s between loop searches |
| `loop_submap_half_range` | `5` | **int**, keyframes on each side of the candidate |
| `loop_submap_resolution` | `0.1` | m, voxel size of the GICP submap |
| `loop_gicp_max_corr_dist` | `1.0` | m, max GICP correspondence distance |
| `loop_gicp_num_threads` / `loop_gicp_num_neighbors` | `4` / `20` | **ints** |
| `loop_noise_xy_sigma_m` / `loop_noise_yaw_sigma_deg` | `0.05` / `1.5` | sigmas of the loop edge, which constrains only world x / y / yaw (`PlanarLoopFactor`); `<= 0` = use the fitness as variance |
| `keyframe_tilt_sigma_deg` | `0.5` | holds each keyframe's roll / pitch to pointlio's; `<= 0` = off |
| `loop_robust_kernel` / `loop_robust_kernel_scale` | `huber` / `5.0` | **string** `huber` / `cauchy` / `none`, scale in loop-noise sigmas |
| `loop_inlier_dist` | `0.2` | m, an overlap point this close to the submap is an inlier |
| `loop_min_overlap_ratio` / `loop_min_inlier_ratio` | `0.3` / `0.6` | overlap / source points, inliers / overlap points |
| `loop_min_xy_info_ratio` | `0.0` | corridor degeneracy gate (GICP x / y information eigenvalue ratio); `<= 0` = off, still logged |
| `loop_max_drift_ratio` | `0.05` | a loop may move the keyframe by at most this fraction of the path between its keyframes; `<= 0` = off |
| `loop_radius_drift_scaled` | `true` | radius search reaches as far as the drift gate allows (capped at `loop_search_radius` + 3 × `loop_gicp_max_corr_dist`); `false` = `loop_search_radius` only |
| `loop_max_candidates` | `3` | **int**, radius candidates verified per search |
| `loop_sc_enabled` | `false` | Scan Context global candidates |
| `loop_sc_max_range` / `loop_sc_dist_tresh` | `20.0` / `0.2` | m, descriptor radius / descriptor distance gate |
| `resume_align_scans` / `resume_align_skip_scans` | `10` / `5` | **ints**, scans accumulated for the alignment / passed over after the LIO reset |
| `resume_align_timeout_sec` | `15.0` | s, wait for those scans, pointlio's IMU initialisation included |
| `resume_min_inlier_ratio` / `resume_min_scan_inlier_ratio` | `0.75` / `0.3` | alignment gates: inliers / overlap points (stricter than a loop's), inliers / all scan points. The other registration settings are the `loop_*` ones |
| `resume_max_tilt_deg` | `3.0` | deg, the most the run's up may differ from the saved map's (the alignment turns it onto the map's); above it the resume is refused as a registration gone wrong |
| `resume_target_radius_m` / `resume_target_z_band_m` | `12.0` / `1.5` | m, saved keyframes this close to a candidate are its registration target; the z band is also the storey a hint's z selects |
| `resume_hint_radius_m` / `resume_hint_yaw_deg` | `3.0` / `45.0` | candidates around a hint |
| `resume_use_last_pose` | `true` | a resume without a hint first tries the localizer's last pose, when it is for the map being resumed; `false` = always search |
| `resume_last_pose_file` | `""` | that file; set by the launch (`last_pose_file:=`, default `<workspace>/config/state/<robot_id>/last_pose.json`). `""` = none |
| `resume_last_pose_radius_m` / `resume_last_pose_yaw_deg` | `1.0` / `20.0` | how far from that pose the robot may register; farther is a stale file and the map is searched |
| `resume_candidate_spacing_m` / `resume_yaw_step_deg` | `1.0` / `15.0` | the global search's grid |
| `resume_max_registrations` | `10` | **int**, candidates registered per alignment |
| `resume_search_timeout_sec` | `10.0` | s, wall time for those registrations |
| `resume_ambiguity_ratio` | `0.9` | a second place scoring this close to the best refuses the global search |
| `resume_anchor_xy_sigma_m` / `resume_anchor_yaw_sigma_deg` / `resume_anchor_z_sigma_m` | `0.02` / `0.2` / `0.02` | how firmly a resumed run's first keyframe is held at its aligned pose |
| `resume_loop_z_sigma_m` | `0.0` | m, world-z sigma of a loop against a saved keyframe; `<= 0` = off (planar only) |
| `map_cloud_resolution` | `0.2` | m, voxel size of the published map |
| `map_cloud_pub_period` | `3.0` | s, minimum gap between map publishes |
| `map_clean_enabled` | `true` | spawn `clean_map` after a save with patches |
| `map_clean_voxel_size` | `0.1` | m |
| `map_clean_max_range` / `map_clean_min_range` | `20.0` / none: `0.5` G23, `0.5` M20 (model file) | m, judging range / robot-body cut-off. Points outside are not judged and stay in `map.pcd`. `max_range` is not the lidar's range; keep it below it |
| `map_clean_lidar_height` | none: `0.481` G23, `0.60` M20 (model file) | m, Point-LIO's body frame (the IMU) above the floor (`0.68` with `seyond`); also rebuilds a hint-less resume's keyframe z from the localizer's `ground_z` |
| `map_clean_floor_band` | `0.25` | m, band around the floor exempt from the sparse rule |
| `map_clean_floor_band_dynamic` | `0.1` | m, the dynamic rule starts this far above the floor, inside `floor_band`, so that feet and ankles go too |
| `map_clean_floor_radius` | `10.0` | m, keyframes within this set a cell's floor |
| `map_clean_dynamic_max_height` | `2.0` | m, top of the people window |
| `map_clean_dynamic_miss_ratio` / `map_clean_dynamic_min_miss` | `2.0` / `3` | dynamic rule; `min_miss` is an **int**, `<= 0` = off |
| `map_clean_sparse_min_hits` | `2` | **int**, sparse rule; `<= 1` = off |
| `map_clean_track_clear_radius` | `0.2` | m, the robot's-own-path rule ("Cleaning map.pcd"); under the body's half-width; `<= 0` = off |
| `map_clean_track_clear_height` | none: `0.6` G23, `0.8` M20 (model file) | m above the floor the path rule clears up to: the Workspace planner's `body_clearance` for that model |
| `map_clean_clip_below_floor` | `true` | stop rays at the floor |
| `map_clean_octomap` | `false` | also write `octomap.bt` |
| `map_clean_floor_fill_radius` | `3.0` | m, infer floor in `octomap.bt` this far from the path; `<= 0` = off |
| `map_clean_nice` | `10` | **int**, the clean's nice value |

Every value is a double unless marked int or string (the `true` / `false` switches are bools).
**Write doubles with a decimal point** (`10.0`): a bare `10` for a double, or `5.0` for an int,
kills the node at startup.

### Experiments

Two environment variables of `pgo_node`, off when unset and not parameters yet. Both are for
replays: neither has a test.

| Variable | Effect |
|---|---|
| `PGO_LOOP_Z_SIGMA=<m>` | each loop within the run also holds the z difference its registration found, with this sigma. No robust kernel: one wrong loop's height pulls the map |
| `PGO_AHRS_TOPIC=<topic>` | a keyframe's tilt prior takes its up from this `sensor_msgs/Imu`'s orientation (the M20's `/IMU`), averaged within 50 ms, instead of Point-LIO's. Not in a resumed run; a message without an attitude is ignored |

### Loop verification

Each search (every keyframe, at most every `loop_search_period` after an accepted loop) collects
candidates and GICP-registers the current keyframe onto an 11-keyframe submap around each:

- **Radius candidates.** Past keyframes at least `loop_time_tresh` old, within
  `loop_search_radius` of the current estimate in z, and in xy within what the drift gate would
  accept for that pair: `max(loop_search_radius, loop_max_drift_ratio × path)`, capped at
  `loop_search_radius` + 3 × `loop_gicp_max_corr_dist`, the coarse stage's reach
  (`loop_radius_drift_scaled`). Nearest first, up to `loop_max_candidates`, each more than a
  submap apart; the one with the best inlier ratio wins. One beyond `loop_search_radius` is
  registered coarse to fine like a Scan Context one.
- **Scan Context** (`loop_sc_enabled`), only when no radius candidate passed. It compares
  gravity-levelled scan descriptors instead of positions, so it finds a revisit after more drift
  than the radius search reaches. Its yaw estimate seeds a coarse GICP (3× voxel, 3×
  correspondence distance) before the normal one.
- **Gates.** Over the overlap only (source points with a submap point within the 1 m
  correspondence distance): overlap ratio, inlier ratio, mean squared distance; optionally the
  corridor degeneracy ratio. Then the **drift gate**: the correction must be at most
  `loop_max_drift_ratio` of the path driven since the target. Look-alike places (symmetric
  corridors, the far side of a hall) align with a good inlier ratio but ask for a jump of their
  separation; Scan Context only considers targets this gate could pass.
- **Planar, robust loop edge.** A 6-DOF loop edge bends the chain into a double floor, so the
  `PlanarLoopFactor` corrects only world x / y / yaw and leaves z / roll /
  pitch to the gravity-aligned odometry. It carries a Huber kernel, and the update iterates until
  the newest keyframe settles.
- **Against a resumed map** the same search runs over the saved keyframes too, with three
  differences: a saved keyframe is always past the time gate, the path of its drift gate is the
  whole of the run so far, and a submap stops at a session's first and last keyframe (index
  neighbours across a session boundary are not neighbours on the ground). The edge is unary, on
  the new keyframe (see Resuming a saved map).
- **Logged.** Every candidate prints a `[PGONode][loop] candidate` line with its numbers and why
  it was rejected; every accepted loop prints two more lines with the correction and the
  keyframes' z before and after, and against a saved keyframe the `registered dz`. Calibrate the
  gates from these on a replay.

`test/test_loop_closure.cpp` drives a synthetic, symmetric hall with drifting odometry through all
of this (`LOOP_DEBUG=1` prints every candidate against the ground truth).

## Running

```bash
ros2 launch syncai_mapping mapping.launch.py                                      # config/system.ini from ~/robot_ws
ros2 launch syncai_mapping mapping.launch.py system_config:=/path/to/robot01.ini
ros2 launch syncai_mapping mapping.launch.py map_cloud_dir:=/dev/shm/syncai_pgo   # /<robot_id> is appended
ros2 launch syncai_mapping mapping.launch.py start_on_launch:=true                # bag replay
ros2 launch syncai_mapping mapping.launch.py last_pose_file:=/path/to/last_pose.json   # the localizer's, for resume_mapping
```

This starts no LIO: run `syncai_pointlio` first. In the mapping session it is the second pane of
the `lio` window in `start_mapping.yaml`.

Without a backend:

```bash
ros2 service call /<robot_id>/pgo/start_mapping syncai_common/srv/StartMapping "{reset_lio: true}"   # robot still
ros2 service call /<robot_id>/pgo/save_maps syncai_common/srv/SaveMaps \
  "{file_path: '/home/syncrobotic/robot_ws/map/<name>', save_patches: true, octomap: 1}"   # directory must exist; 1 = build the 3D map
ros2 service call /<robot_id>/pgo/reset_mapping syncai_common/srv/ResetMapping "{reset_lio: true}"   # robot still
# Resume a saved map (robot still, inside it), then save under ANOTHER name. Without use_hint the
# localizer's last pose on that map is tried, then the saved map is searched for the robot.
ros2 service call /<robot_id>/pgo/resume_mapping syncai_common/srv/ResumeMapping \
  "{map_path: '/home/syncrobotic/robot_ws/map/<name>', reset_lio: true, use_hint: true, x: 1.0, y: 2.0, z: 0.0, yaw: 0.0}"
```

Checking it:

```bash
ros2 topic echo /<robot_id>/pgo/mapping_status --qos-durability transient_local --qos-reliability reliable
ros2 topic echo /<robot_id>/pgo/map_cloud_file --qos-durability transient_local --qos-reliability reliable
ros2 run tf2_ros tf2_echo map <robot_id>/pointlio_odom   # identity while idle
ls /dev/shm/syncai_pgo/<robot_id>                        # newest two map_cloud_<seq>.pcd; empty while idle
```

| Log line | Meaning |
|---|---|
| `[PGONode] inputs: /robot01/pointlio/body_cloud_dense + …` | names derived from the namespace; no `/robot01` prefix means the node is not under `/<robot_id>/pgo` |
| `[PGONode] idle until start_mapping or resume_mapping is called; …` | normal at launch |
| `[PGONode][loop] target 44 -> source 252 \| fitness … \| GICP moves source by …` | a loop was accepted; `saved-map target, registered dz …` when the target is a resumed map's keyframe |
| `[PGONode][resumeMappingCB] candidate at (x, y, z) yaw … \| coarse … \| … \| passed` | one registered candidate of a resume's alignment, with why it was rejected |
| `[PGONode][resumeMappingCB] Resumed the saved map (N keyframes): the robot is at …` | the resume succeeded; the line ends with how it was found and how far the run's up was turned onto the saved map's |
| `[saveMapsCB] Map saved (N keyframes). Mapping stopped …` | the run ended |
| `LIO reset service … is not available` / `Timed out waiting for the LIO reset` | start or reset refused: pointlio is down |
| `[PGONode] cannot create map_cloud_dir …` | the file hand-off is off for this run; the node keeps running |

## Gotchas

- **The ROS interface is a cross-repo contract.** The backend calls the services, reads
  `mapping_status`, `map_cloud_file` and `/dev/shm/syncai_pgo/<robot_id>`, and expects the
  `map/<name>/` layout. Change none of it without updating the other side.
- **The node comes up idle.** A session that never calls `start_mapping` or `resume_mapping`
  maps nothing.
- **`resume_mapping` blocks for tens of seconds** (the load, the LIO reset, the scans, the
  search), all of it in `RESETTING` but the load. Size the caller's timeout for it.
- **`<robot_id>/pointlio_odom` must match pointlio's `world_frame`.** If pointlio's ever changes,
  update `PGONode::loadParameters()`, or the correction lands on a frame nobody uses.
- **GTSAM 4.2.0 is not in `package.xml`.** It is source-built into `/usr/local` by the Dockerfile
  (system Eigen, no `-march=native`); a GTSAM with bundled Eigen crashes alongside PCL.
- **Build in Release.** The CMake default; a debug build cannot keep up on the Jetson.
- **`cpplint` and `ament_cmake_copyright` are off**, because `pgos/` has no per-file licence
  headers (the package `LICENSE` covers it).

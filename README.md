# SyncAI-Robot-3D-Mapping

The ROS 2 package **`syncai_mapping`** (C++17, `rclcpp`): SyncAI's mapping back end. The repo root
is the package itself, pulled into SyncAI-Robot-Workspace with vcstool as `src/syncai_mapping`.

It has two executables:

- **`pgo_node`**: a pose graph over `syncai_pointlio`'s odometry and dense body clouds. It picks
  keyframes, closes loops (small_gicp GICP + GTSAM iSAM2), broadcasts the
  `map → <robot_id>/pointlio_odom` correction, streams the "map so far" to the operator console,
  and serves `start_mapping`, `resume_mapping`, `save_maps` and `reset_mapping`. It runs only in
  the mapping session; in navigation `syncai_localizer` owns the same TF.
- **`clean_map`**: a detached job `pgo_node` starts after each save. It rewrites the saved
  `map.pcd` without people and one-off returns, and, when the save asks for it (`octomap`, else
  `map_clean_octomap`, off by default), writes `octomap.bt`, the occupancy tree `syncai_global_planner`'s `Octo3D` plans 3D global paths on.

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

Source layout: `src/pgos/` is the pose graph (upstream-derived, MIT), `src/pgo_node_impl.cpp` is
the ROS node, `src/dynamic_removal/` is the map cleaning and the ground patches, and `src/apps/`
holds one entry point per executable, named after it.

Paths below such as `~/robot_ws`, `config/system.ini` and `map/<name>` refer to the robot's
SyncAI-Robot-Workspace deployment.

## Inputs

| Topic | Type | Use |
|---|---|---|
| `/<robot_id>/pointlio/body_cloud_dense` | `sensor_msgs/PointCloud2` | the keyframe scan, body frame (x / y / z / intensity) |
| `/<robot_id>/pointlio/lio_odom` | `nav_msgs/Odometry` | the keyframe pose in `<robot_id>/pointlio_odom` |

| `/<robot_id>/<image_topic>` | `sensor_msgs/CompressedImage` | optional: the camera frame each keyframe keeps (see A coloured map) |
| `/<robot_id>/<camera_info_topic>` | `sensor_msgs/CameraInfo`, latched | optional: that camera's model, read once |

The first two names, the LIO reset client `/<robot_id>/pointlio/reset` and the frames are **not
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
stacks those copies, re-voxelising every 2 M points, so it never holds a second dense copy of the
run. A resumed map appears with the run's first keyframe, a scan after `resume_mapping` returns.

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

`file_path` must be an existing directory. `octomap` decides whether this save's clean also
builds `octomap.bt`: `OCTOMAP_ON` / `OCTOMAP_OFF`, or `OCTOMAP_DEFAULT` (0, what a caller that
sets nothing sends) for `map_clean_octomap`. Any other value is refused before anything is
written. The choice is recorded as the sidecar's `params.octomap`. The node writes:

| File | Content |
|---|---|
| `map.pcd` | all keyframes in their corrected global poses, binary, not voxel-filtered; later replaced by `clean_map`'s output. Streamed one keyframe at a time through `map.pcd.save.tmp` and renamed: the merge is never held in memory, and a failed save leaves the previous file whole |
| `patches/<i>.pcd` | (with `save_patches`) one body-frame cloud per keyframe |
| `poses.txt` | (with `save_patches`) `<i>.pcd tx ty tz qw qx qy qz` per keyframe |
| `sessions.json` | (with `save_patches`, a resumed run only) where each mapping run begins in `poses.txt`: `{"version": 1, "sessions": [{"first": 0, "count": 812}, {"first": 812, "count": 240}]}`. A save of a single run writes none and removes a stale one. Read back by `resume_mapping` and by the clean |
| `images/<i>.jpg`, `images.json` | (with `save_patches`, a run with a camera only) the camera frame of keyframe `i`, the bytes as received, and the camera they came from (see A coloured map). A save removes the previous ones first |
| `map_clean.recipe.json` | (with `save_patches` and `map_clean_enabled`) the cleaning status |
| `map_rgb.pcd` | written later by `clean_map`, for a map with `images.json`: `map.pcd`'s points with a colour each; a save deletes the previous one first |
| `mesh/` | not written: a mesh made from this map by another tool; a save deletes it, since it is of the map that was there |
| `octomap.bt` | written later by `clean_map` (with `map_clean_octomap`); a save deletes the previous one first |
| `octomap_edits.json` | not written: the ground patches the console's editor saved (see Ground patches); a save leaves it |
| `octomap.raw.bt` | not written: `apply_octomap_edits`'s copy of the tree before patching; a save or a new tree deletes it |

No file names the map or holds an absolute path, so a map directory can be renamed freely.

**Rows of `poses.txt` are consecutive steps of one walk only within a session.** After a resume
the saved map's keyframes come first and the new run's follow, indices in one sequence; between
the two the robot was somewhere else. `sessions.json` is that boundary, and a reader that walks
the track (the planner's stair and gap links) must break at it.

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
- **The floor band is exempt** from the sparse rule (the floor is sampled thinly), and the dynamic
  rule starts only `floor_band_dynamic` above the floor, so feet are judged. The floor height is
  taken per level from nearby keyframes, within `floor_radius`: the highest level at or below the
  voxel. Where the voxel could be a person on the nearest keyframe's level (up to
  `dynamic_max_height` above it), only levels with a keyframe within 3 m of the nearest one's
  distance count, so a stair landing metres away does not become the floor of the corridor beside
  it.
- **Only points within `max_range` (20 m) are judged.** Farther points are kept, not removed. A
  larger value judges sparse, far returns and long, error-prone rays, which removes real
  structure; people near the path are judged from closer keyframes anyway.
- **Rays stop at the floor** (`clip_below_floor`), so reflections under a glossy floor do not
  carve away voxels below it.
- **`octomap.bt`** (`map_clean_octomap`): the same scans in an `OcTree` at `voxel_size`, free space
  as well as occupied, since a planner must tell observed-free from never-seen. It is filled in
  the misses pass, which already ray-casts every scan. Space no ray reached (behind walls, under
  the floor) has no node, i.e. is **unknown**. It agrees with the cleaned `map.pcd`: a removed
  voxel is free if a ray passed through it (where a person stood) and unknown if none did (a
  reflection outside a window). **A hit floor voxel stays occupied**, like the floor band's
  exemption from the cleaning: the lidar sees the floor only at grazing angles, and the rays to
  far floor points otherwise carve the near floor free (under the path only 31 % of the floor
  columns were occupied on dp1f_1008_2_v2; 96 % with this). On dp1f_1008_2_v2 (2004 keyframes) it took the clean from
  142 s to 208 s and its peak memory from 1.0 to 2.0 GB, for a 2.8 MB file. A tree that runs out of
  memory is dropped and `map.pcd` is still cleaned.
- **Floor fill** (`floor_fill_radius`, 3 m): even so, the floor 1-3 m from the path has gaps
  (the shadows of shelves and walls, sampled too thinly), and a legged robot's planner needs ground
  under every step. The tree (not `map.pcd`) gets those gaps closed at the height of the floor next
  to them: a column within that radius of a keyframe on the same level, **enclosed** (hit floor or
  an obstacle within 0.6 m on both sides along some line, so a pool or pit wider than 1.2 m stays a
  hole), with space up to 0.5 m above seen free and empty and nothing hit up to 1 m below (a stair down, a drop). Enclosed, not grown outward:
  grown outward it ran through doors, windows and glass fronts into fans of floor outside the
  building. On dp1f_1008_2_v2 it adds 43 k voxels; of the columns with open space above, 89 % (1-2
  m from the path) and 71 % (2-3 m) then have floor, from 72 % and 40 %. A hole no ray looked into
  is not caught; hence the radius.
- **The robot's own path** (`track_clear_radius`, `track_clear_height`, 2026-11-26). The ratio
  cannot take someone who stood still for about as many scans as saw through them: on dp_1125
  (M20, robot01) the operator stood at a stair foot the robot had just walked through, hit by
  ~20 scans and seen through by 10–30, and the planner found the stair cut off from its floor;
  a door shut on another pass is the same. But where the robot walked its body was, so within
  the radius of the track, from the floor band up to the planner's body clearance, a voxel seen
  through at least `dynamic_min_miss` times goes however often it was hit, and is free in the
  tree. Only level stretches count (the track's height within 0.1 m over 8 keyframes either
  side, segments under 1 m): on stairs and landings a keyframe's floor is not the tread under
  the body. The radius stays under the body's half-width so that a wall stays with the passes
  ~0.1 m apart, and the band starts above the floor band so that a kerb stays. A resumed map's
  voxel that stands from a later run on is not cleared. What it cannot tell apart: something the
  robot pushed aside or stepped over within the radius goes too. On dp_1125 (2430 keyframes) the
  level-stretch test left 524 segments out, and the rule took the operator and the door and a
  few single voxels, and no wall or tread.
  `test/test_map_clean.cpp` holds a blocker that stood on the path after the robot passed.
- **A resumed map is judged run by run where its runs disagree** (`sessions.json`). Counted over
  every keyframe alike, something that arrived between two runs has a person's signature: hit by
  the new run's few keyframes, seen through by every old one that looked at the empty spot. It
  went from `map.pcd` and, as free space, from the tree the planner walks on. So H and M are also
  kept per run, and a voxel the rule calls dynamic is **kept when it stands from some later run
  on**: counting that run and the ones after it only, at least `sparse_min_hits` hits and not
  dynamic. Such a voxel is set occupied in the tree, because the old misses hold its log-odds at
  the clamp and two hits do not lift it back over the threshold.
  - Something that **left** is still removed (no later hit to stand on), once the new run has
    looked through it often enough. A person is removed in whichever run they walked.
  - **A person who stood still for every scan a later run took of that place is a thing that
    arrived**, and stays. One run has the same limit.
  - One run, a map without `sessions.json` or with one that does not fit its `poses.txt`
    (`sessions_warning` in the measurements) is cleaned exactly as before.
  - On a 661-keyframe replay cut into two runs with nothing known to have changed between them,
    641 of 94 995 dynamic voxels were kept this way (0.09 % of the map's points), a few per
    place over 236 cells of 2 m: thin structure one run saw through and the other only hit. It added
    1 s to a 71 s clean.
  - A height error between the runs above the floor band (0.1 m) still puts one run's floor in
    the other's dynamic band.
  - `test/test_map_clean.cpp` runs the clean on a generated room with a crate that arrives,
    leaves, or is there for two scans.
- **Process model.** A detached child process (`posix_spawn`, own session, `nice`), so it survives
  a mode switch and the OOM killer picks it before `pgo_node`. One clean runs per host (a `flock` on
  `/dev/shm/syncai_pgo/clean_map.lock`). A new save into the same directory stops the old clean.

**Status** is `map_clean.recipe.json`: `converting` → `ok` / `failed`, with `started_at`,
`finished_at`, the `params` used and, on `ok`, the `measurements`; `octomap_written` says whether
`octomap.bt` came with it (`octomap_error` says why not), `sessions` how many mapping runs the
clean told apart, `session_kept_voxels` how many voxels a later run kept and
`track_cleared_voxels` how many the path rule removed, the `rgb_*` ones what became of the
colour (see A coloured map). A hard kill leaves it at
`converting` with the raw map. **A 2D map made while it says `converting` came from the raw map**;
redo it once it reads `ok`.

While it runs, `converting` also carries `"progress": {"stage": "misses", "fraction": 0.42}`,
rewritten at most once a second: `fraction` is how much of the whole clean is done (0 to 1, never
1 — `ok` says done), which is what the console's bar is drawn from; `stage` is `hits`, `misses`,
`tree`, `map` or `write`, for a person reading the file. There is none before the clean has the
host's lock, so a queued clean reads as `converting` with no progress. The stages' shares of the
time are `overallFraction` in `recipe.cpp`, timed on one 3026-keyframe site with the tree (308 s
on a dev machine: hits 3 s, misses 220 s, tree 11 s, map 74 s, write 1 s; the `misses` pass is
about 70 % of it).

Run by hand to re-clean any save with `patches/` + `poses.txt`; with `--octomap 1` this is also
how to convert one to `octomap.bt` offline. It rewrites `map.pcd` too, identically for the same
params (it re-cleans from the raw patches). A bare `map.pcd` cannot be converted: without scan
origins there is no free space.

**A hand run starts from the map's own parameters**: the `params` of the `map_clean.recipe.json`
already there (what `pgo_node` cleaned it with, the robot model's body among them), with the
options given on the command line laid over them, so a bare `clean_map map/<name>` re-cleans an
M20's map as an M20's. That includes the save's `octomap` choice: a map saved with its 3D map gets
the tree rebuilt, `--octomap 0` to leave it out. The robot's body, `--min-range`,
`--lidar-height` and `--track-clear-height`, has no default: on a directory with no sidecar (or
one written before a key existed) the three must be given, and the tool exits 1 naming the one
it lacks rather than clean around another robot's floor.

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

### A coloured map

With a camera (`image_topic` set, the G23's model file), a map also gets `map_rgb.pcd`: the
points of `map.pcd`, the same ones in the same order, as `x y z rgb` (PCL's `PointXYZRGB`).
`map.pcd` and `octomap.bt` are what they were; nothing that navigates reads the colour.

- **`pgo_node` keeps one camera frame per keyframe.** A keyframe is one scan, motion-compensated
  to its own stamp, so a frame taken at that stamp shows its points where the camera's mount
  puts them: no pose is interpolated. The node holds the last 3 s of frames while mapping and
  gives each keyframe the one nearest `stamp + image_latency_sec`, if within `image_max_dt_sec`;
  that frame often arrives after the keyframe was made, so the choice is made a tick later, or
  at the save. Frames are held as the JPEG bytes received (about 150 KB a keyframe, in RAM
  until the save) and written unchanged.
- **`images.json`** is the camera as it was at the save: `camera_info`'s model and the mount
  from TF (`<robot_id>/<camera_body_frame>` → `camera_info`'s frame), so a later URDF or
  calibration change does not move an old map's colours. `dt` is frame stamp − keyframe stamp,
  `latency` already taken off. No map name, no absolute path.

  ```json
  {"version": 1,
   "camera": {"model": "equidistant", "width": 1280, "height": 720, "k": [9], "d": [4],
              "t_body_camera": {"xyz": [3], "quat_xyzw": [4]}},
   "latency": 0.0,
   "frames": {"0": {"dt": 0.010}, "1": {"dt": 0.007}}}
  ```
- **`clean_map` colours in its map pass.** Each kept point is projected into its own keyframe's
  frame (`equidistant`, `plumb_bob` or `rational_polynomial`; another model is refused with the
  reason) and takes that pixel. A point is not coloured from behind the camera, past the angle where
  a fisheye's polynomial folds back, or from a pixel that **moves with the camera** — the lens
  barrel round a fisheye's image circle, the robot's own body in view (the M20's front camera sees
  its own nose). Over some 50 keyframes of the map, each with the next one, the clean masks the
  pixels that change from one frame to the next less than a quarter of what the picture does (the
  body; not its spread over the run, since its brightness follows the light from hall to yard) or
  that are darker than 40 in most of them (the barrel, whose edge flares), grown 20 px
  (`rgb_image_masked`, the share of the frame; no mask when the picture hardly changes, a robot that
  hardly moved, or when it would be over half). A lidar sees all round and the camera forward only,
  so most points are seen by no frame: such a point takes the colour of its 0.1 m voxel — the mean
  of every frame's pixels of it, each weighted by how well exposed it is (most at mid brightness)
  over its range — or, where no point of the voxel was seen, grey from its intensity. A pixel burnt
  out to white (every channel at 250 or more) gives way to its voxel's colour too.
- **The frames are levelled first.** The camera's exposure and white balance change along a
  run, so one wall is two colours in two frames. The clean solves a gain per frame and channel
  (least squares on the log colours of the voxels more than one frame saw; `solveGains`) and
  colours every point under its frame's gain. Each gain is held to 1 by a tenth of its frame's
  evidence: frames that overlap agree, and a run from a dark hall into daylight is still not
  made one exposure.
- **Colour never fails the clean.** No `images.json`, an unreadable one, a camera model it does
  not know, out of memory: `map.pcd` and `octomap.bt` are written as always, and the sidecar's
  `rgb_error` says why there is no `map_rgb.pcd`. A keyframe whose JPEG is missing or broken
  costs only its own points' colour.
- **The sidecar's `measurements`** say what happened: `rgb_written`, `rgb_keyframes` (frames read),
  `rgb_points_seen` / `rgb_points_filled` (coloured from a frame / from their voxel; the rest are
  grey), `rgb_gain_min` / `rgb_gain_max` (the least and most a frame was brightened by the
  levelling, 1 = as exposed), `rgb_image_masked` (share of the frame never used, 0 = none) and
  `rgb_color_std`, the mean over voxels of the spread of brightness among the points seen in one
  voxel — lower is frames that agree, which is what `image_latency_sec` is set by.
- **`resume_mapping` carries the saved frames on** only when the camera now is the camera then
  (model, size, `k`, `d`, mount); otherwise the new map is saved without the old run's frames,
  with a warning naming what differs. The save says how many keyframes kept a frame.

`image_latency_sec` was measured on robot01's lobby run (2026-12, 145 keyframes, camera at 30 Hz
beside a 10 Hz lidar): re-picking every keyframe's frame at a shifted time and re-cleaning gave
`rgb_color_std` 23.9 at −90 ms, 22.6 at −57, 20.8 at −23, **19.5 at +10** (what `0.0` picks),
21.4 at +43, 22.9 at +77, 23.8 at +110: the minimum sits within a frame of zero, so it stays 0.
The M20's RTSP cameras stamp a frame 40 ms after its exposure (m20_103, 2026-12: the image's
flow against `lio_odom`'s yaw rate, turning in place; front 40 ms, rear 38 ms), which its model
file sets. Re-picking `m20_103_1218`'s frames (3303 keyframes, camera at 10 Hz) at +40 ms took
`rgb_color_std` from 22.7 to 21.6, levelling the frames from there to 20.8, and masking the
whole of its nose to 18.6 (unmasked, the nose colours the floor just ahead of the robot, in dark
arcs along the path).

Not compensated: the robot's motion over `dt` (≤ 50 ms), and what changes with the view (a
shiny floor's reflections). The mount is the URDF's; a robot whose camera sits off it is
coloured off by that much.

### Ground patches

The floor fill closes only enclosed gaps, and a floor no ray looked into stays unknown, so the
planner refuses it — a corridor the lidar only glanced at, the far side of a hall. An operator who
knows it is floor paints it in the console's ground editor, which the backend records as
`map/<name>/octomap_edits.json`: absolute OcTree keys (16 bits an axis, the map origin at 32768)
of the voxels to make floor, one per xy column, with the resolution they were painted on. The
standalone viewer's export has the same shape. `apply_octomap_edits` is what puts them in the tree:

```bash
ros2 run syncai_mapping apply_octomap_edits map/<name>            # [--clearance <m>] [--edits octomap_edits.json]
# exit 0 ok · 1 usage · 2 no octomap.bt / no record / unreadable record · 3 failed
```

- Each key becomes an occupied voxel, and the `clearance` (the planner's `body_clearance`)
  above it is marked observed-free — the planner rejects a floor with unknown space over it
  (`no_free_above` / `clearance_unknown`). A voxel already occupied in that band is left: a wall
  foot or a shelf, which the planner then refuses on its own, rightly.
- **The clearance is the robot's**, 0.6 m on a G23 and 0.8 m on an M20, and has no default here:
  a patch cleared 0.6 m high is still refused by an M20's planner. Not given, it is the
  `track_clear_height` in the map's `map_clean.recipe.json`, which each model's params file sets
  to that same `body_clearance`; with no sidecar (or one from before that key) the tool exits 1
  and asks for `--clearance`.
- **It starts from `octomap.raw.bt` every time.** The first apply copies the clean's tree there;
  later ones read it and rewrite `octomap.bt` (`.tmp` + rename), so the result is a function of
  the record alone, a patch erased in the console really goes, and a rerun is idempotent. A new
  save and a new tree from `clean_map` both delete the copy, since the old one would describe the
  previous tree; `octomap_edits.json` stays, like `keepout.json` — the keys are that save's map
  frame, so after a new mapping run into the same directory they are the operator's to redraw.
  A resumed map keeps the saved map's frame, so a record copied to it (with `keepout.json`)
  still names the same voxels; apply it once the new tree is there.
- The record's `res` must be the tree's (exit 2 otherwise): keys index cells.
- The planner loads the tree once at start, so a patched map needs the navigation session
  restarted to take effect. Not yet: `clean_map` applying the record itself when it writes a new
  tree, which would keep the patches through a re-clean.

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

- **The saved keyframes are frozen.** They are constants: never given to iSAM2, never written.
  The map frame is the saved map's, bit for bit, so waypoints, `keepout.json` and
  `octomap_edits.json` made in it stay valid. The price is that the saved map's own drift is not
  corrected by the new data; the new run is pulled onto it.
- **What ties the run to them**: its first keyframe is held where the alignment put it
  (`resume_anchor_*`), and every loop against a saved keyframe is a unary factor on the new one
  (`PlanarAnchorFactor`: the planar loop measurement with a fixed target). Such loops skip the
  time gate (a saved keyframe is from another run) and their drift gate counts the path since the
  run began. They start with the run's first keyframes and recur every `loop_search_period` while
  the robot is on mapped ground.
- **The run takes the saved map's up.** Both frames are gravity-aligned, but each by its own
  static IMU initialisation, and two of those do not agree: on robot01 two runs begun 85° apart
  in heading levelled themselves 0.76° apart, where two begun at one pose differed by 0.08°
  (an error of about half a degree that turns with the sensor: an accelerometer bias by its
  signature, not measured as one). So the alignment is the whole `map ← odom` transform, the
  registration's roll / pitch included (reported as `tilt_residual_deg`), and each new
  keyframe's tilt anchor holds it to the saved map's up, not to pointlio's own. Dropping that
  tilt, as this did at first, left the new run leaning on the saved map by 1 cm a metre: on that
  replay (`record/resume_a` + `resume_b`, 71 + 146 keyframes) the floor both runs saw differed
  by more than 3 cm in 56 % of its 0.5 m cells, 17 % with the tilt kept, and new keyframes more
  than 3 m from the start sat 2.9 cm under the saved ones beside them, 0.4 cm now. Above
  `resume_max_tilt_deg` the resume is refused: that much is a registration gone wrong.
- **Height is otherwise pointlio's.** What one registration leaves of that tilt, and pointlio's
  own drift in z (2-3 cm over the 45 m of that replay), stay in: loops are planar. Every loop
  against a saved keyframe logs its `registered dz`. `resume_loop_z_sigma_m > 0` makes such a
  loop also hold its keyframe's height (`HeightPriorFactor`); it is off, because on that replay
  the six such loops' dz scattered by about 1.5 cm, the size of what they would correct.
- **Without a hint, the localizer's last pose comes first.** `syncai_localizer` saves its last
  trusted pose during navigation (`config/state/<robot_id>/last_pose.json`: the map's directory
  name and the lidar body's x / y / yaw in it, the parked pose included once the robot has stood
  for 5 s). After "navigate on the map, switch to mapping, resume" the robot stands where that
  file says, so the caller needs no pose. Used only when the file is for the map being resumed,
  and never trusted by itself: the robot must register within `resume_last_pose_radius_m` /
  `resume_last_pose_yaw_deg` of it (1 m / 20°, with none of a hint's slack), because a pose a
  localizer saved is right to centimetres or it is stale. A robot driven in the mapping session
  or carried since then fails that and **the whole map is searched instead**; unlike a caller's
  hint, a stale file does not fail the call. The response's `method` is `METHOD_LAST_POSE` when
  it was used. On the `resume_a` + `resume_b` replay: one registration and 5.8 s with the file,
  8.7 s with a stale one (ten registrations more), the same pose to 0.3 mm either way.
  `resume_use_last_pose: false` always searches. It is another package's file: its fields are
  read in `pgos/last_pose_file`, and `mapping.launch.py` derives its path as
  `localizer.launch.py` does. One risk it adds: a stale pose within a metre of a place that
  looks like the one the robot now stands in registers there, and nothing asked a person.
- **A place that looks like another one is refused, not guessed** (global search only): a second
  passing registration elsewhere, scoring within `resume_ambiguity_ratio` of the best. A hint
  settles it. A hint that does not register fails the call and is never retried as a global
  search.
- **`reset_mapping` during a resumed run starts a new, empty map**; it does not go back to the
  start of the resume. `dropped_key_poses` counts the run's own keyframes.
- **Not yet, and it matters**: the planner reads `poses.txt` as one walk. Until it breaks the
  track at `sessions.json`, a resumed map can lay a stair or gap link across the jump between
  its sessions, so do not navigate on one. The clean does read it (see Cleaning map.pcd).

`test/test_resume_mapping.cpp` (the frozen keyframes, the loops against them, the factors) and
`test/test_session_aligner.cpp` (hint, a measured hint and a stale one, global search, look-alike
place, tilt) run on the synthetic hall; `test/test_map_reader.cpp` covers the directory round
trip and `test/test_last_pose_file.cpp` the localizer's file.

### Threading

`src/apps/pgo_node.cpp` runs a `MultiThreadedExecutor`:

- the default group: the timer, both subscriptions, the status timer and `save_maps`, serialised;
- a second group: `start_mapping`, `resume_mapping` and `reset_mapping`, which block on the
  `ResetLIO` call (the resume also on its load, scans and alignment);
- a third group: the `ResetLIO` client, so its response arrives while the caller waits;
- one more for the camera frames and `camera_info`, so that a frame is not dropped behind a
  timer tick's optimisation (the frames' buffer has its own mutex).

`m_pgo_mutex` guards the pose graph; the timer and `save_maps` hold it for their whole body,
start, resume and reset only around the pause and the rebuild (never while waiting on pointlio).
A resume must not hold it while it waits for its scans either: the timer takes it on the thread
that also delivers the pairs. The run state and counters are atomics. The map merge runs on its
own thread from a copy of the keyframes.

## Parameters

From `params/mapping_params.yaml` (keyed `/**/pgo_node:`), then the robot model's
`params/models/<robot_model>.yaml` under the same key (2026-11-24, the layout
`syncai_driver_manager` has). Read once at startup and on every reset; `ros2 param set`
afterwards has no effect. A missing or misspelt key falls back to the default silently, except
the three below that have none.

**Per model.** The launch reads `[system] robot_model` from the system INI (`g23` when the key
is absent) and loads `params/models/<robot_model>.yaml` after the shared file. The keys
that depend on the robot's body, `map_clean_min_range`, `map_clean_lidar_height` and
`map_clean_track_clear_height`, are in the model files only and have **no default in the node**:
the launch refuses a model with no file, and `pgo_node` refuses to start when one of the three
is unset, naming it. A default would be one robot's, and another mapping on it would clean its
floor 10+ cm off and look healthy. `clean_map` and `apply_octomap_edits` run by hand have none
either: they take the body from the map's own sidecar (see "Cleaning map.pcd"). `g23.yaml` holds
the values the shared file had;
`m20.yaml` (DEEP Robotics Lynx M20) the lidar height measured on robot01 (0.60 m: the floor
0.55–0.58 m below the vendor's merged cloud, its IMU 0.0435 m above that) and the G23's body
cut-off as a first guess. A new model's file needs a colcon build before a launch sees it.
`map_clean_lidar_height` must equal the lidar height the Workspace's nav params carry for the
same model.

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
| `image_topic` | `""`; `image_raw/compressed` G23 (model file) | **string**, under `/<robot_id>`: the camera whose frames colour the map. `""` = none: no `images/`, no `map_rgb.pcd` |
| `camera_info_topic` | `camera_info` | **string**, under `/<robot_id>` |
| `camera_body_frame` | `""`; `lidar_top_imu` G23 (model file) | **string**, the URDF link Point-LIO's body frame is, without the `robot_id`; the camera's mount is read from TF against it. Empty with `image_topic` set = an error at startup and no frames |
| `image_latency_sec` | `0.0` | s from a frame's exposure to its stamp (see A coloured map for how it was measured) |
| `image_max_dt_sec` | `0.05` | s, a keyframe takes the nearest frame within this, else none |
| `map_clean_enabled` | `true` | spawn `clean_map` after a save with patches |
| `map_clean_voxel_size` | `0.1` | m |
| `map_clean_max_range` / `map_clean_min_range` | `20.0` / none: `0.5` G23, `0.5` M20 (model file) | m, judging range / robot-body cut-off. Points outside are not judged and stay in `map.pcd`. `max_range` is not the lidar's range; keep it below it |
| `map_clean_lidar_height` | none: `0.481` G23, `0.60` M20 (model file) | m, Point-LIO's body frame (the IMU) above the floor; also rebuilds a hint-less resume's keyframe z from the localizer's `ground_z` |
| `map_clean_floor_band` | `0.25` | m, band around the floor exempt from both rules |
| `map_clean_floor_band_dynamic` | `0.1` | m, the dynamic rule's own exemption: above this the rule applies inside `floor_band` too. People's feet and ankles sit 0.1–0.25 m up and stayed in the map at every stop (dp1f_1012: the operator's, seen once from 3 m ahead, passed through 30–40 times); the floor itself lies within a voxel of the local floor |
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

Every value is a double unless marked int or string (the `true` / `false` switches are bools). **Write doubles with a decimal point** (`10.0`): a bare
`10` for a double, or `5.0` for an int, kills the node at startup.

### Loop verification

Each search (every keyframe, at most every `loop_search_period` after an accepted loop) collects
candidates and GICP-registers the current keyframe onto an 11-keyframe submap around each:

- **Radius candidates.** Past keyframes at least `loop_time_tresh` old, within
  `loop_search_radius` of the current estimate in z, and in xy within what the drift gate would
  accept for that pair: `max(loop_search_radius, loop_max_drift_ratio × path)`, capped at
  `loop_search_radius` + 3 × `loop_gicp_max_corr_dist`, the coarse stage's reach
  (`loop_radius_drift_scaled`). Nearest first, up to `loop_max_candidates`, each more than a
  submap apart; the one with the best inlier ratio wins. One beyond `loop_search_radius` is
  registered coarse to fine like a Scan Context one. A fixed 1 m radius never saw a revisit that
  had drifted further, although the gate would have accepted it (5 m after 100 m).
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
- **Planar, robust loop edge.** A 6-DOF loop edge bent the chain and produced a double floor, so
  there is none: the `PlanarLoopFactor` corrects only world x / y / yaw and leaves z / roll /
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

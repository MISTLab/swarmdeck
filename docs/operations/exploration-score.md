# Exploration archive scorer

Offline only; no stack, networking, or timing extrapolation:

```bash
python3 tools/exploration_score.py RUN --output RUN/exploration-score.json
python3 tools/exploration_score.py /tmp/swarmdeck-lanes/explore-arch/evidence/il3 \
  --evidence-mode il3 --output /tmp/il3-score.json
IL3_EVIDENCE=/tmp/swarmdeck-lanes/explore-arch/evidence/il3 \
  python3 -m pytest -q tests/deployment/test_exploration_score.py
```

`tools.sim_trial.analyze` retains its previous fields and adds `exploration_v2`.
The report's `robots[robot].sessions[session]` contains session-specific metrics;
`metrics` holds fleet diagnostics, not a merger of session goal identities.
`maps` holds archive-level per-robot attribution. Every metric has `value`,
`unit`, `source` (`measured` or `proxy`), `complete`, `reason`, `sample_count`.
Unknown values are null, never passing zeroes. Check each metric's completeness;
a complete capture does not mean every metric is available.

## Evidence and identities

Native C4 events come from `exploration_events.jsonl`, ordered using the replay
exporter's simulated-time ordering and wall→sim interpolation. Null-stamped
events outside the recorded trial wall-time window are ignored before clock
conversion. In-window unplaceable events still fail closed. Malformed,
duplicate or truncated input cannot certify metrics. Extraction
warnings invalidate the native score. Native plan/selector/status payloads are
validated; optional fields are not required. Request boundaries delimit motion
windows. Delayed events retain their original session and cannot complete a new
session's route. Request IDs remain distinct from session IDs. Unidentified
legacy adapter goal events stay `unattributed`, not guessed into native sessions.

`trajectory.csv` is preferred (world ground truth); the existing drone report
loader supplies recorder-state poses only if no trajectory exists. That existing
report's planar, same-time and flight-specific metrics remain unchanged.

## Geometry and time

- `area_m2_per_min`: new attributed ground XY 20 cm columns between coherent
  baseline and final snapshots, divided by elapsed simulated minutes. Each own
  chunk endpoint must match a certified planner floor column and height. No
  baseline means unknown, not an assumed initially empty map.
- `cell_overlap`: 4 m world XY cells observed by at least two robots / union.
  Ground and aerial sets are separate. Fused grids alone are not independent.
- Attribution uses the existing `peer_maps-*.tgz` source manifests, submap robot
  IDs, geometry chunks, SDPG products, and recorder snapshots. All product/chunk
  hashes are checked. Source poses place chunks into their component; recorded
  world calibration and `T_component_navigation` place that component in world.
  Missing source provenance, floor reference, or placement gives null.
  Archived grids reuse `parse_sdpg` and its floor/free-space test. When a
  snapshot's matching grid was not retained (the normal baseline capture),
  its component-digest `.npy` floor points supply the 20 cm floor-height
  reference: the recorder generated these from that snapshot's index-coherent
  grid. Arrays must be finite Nx3 data and are loaded without pickle. A grid
  of another revision is never substituted. Gain across multiple planner
  sessions is deliberately not assigned to individual sessions.
- Aerial `aerial_footprint_m2` and `aerial_volume_m3` count attributed observed
  endpoint columns/voxels at 20 cm, not certified traversable ground or carved
  free volume. They are reported separately from ground area.
- `revisit_fraction` and `false_done` are null with
  `requires_phase2_coverage`. Phase 2 owns coverage/reachability certificates;
  no new certificate input schema is defined here.
- `revisit_first_visit_60s` is always a proxy: fraction of position samples in a
  4 m XY cell first visited strictly more than 60 s earlier. No coverage claim.
- `start_departure_s`: first sample of a persistent exit continuously **more
  than 4 m planar** from the scored window's first sample for at least 60 s,
  relative to that first sample. Single-session runs use the trial window.
  With multiple identified sessions, each window begins at its first request
  (or first event if no request was captured) and ends before the next session;
  both the origin and elapsed time reset to that session's first position sample.
  A cell crossing or brief exit is not departure. Gaps over 2 s break trial
  persistence. `first_exit_s` is only a diagnostic, not an acceptance metric.
- `drone_lead`: largest drone 3-D displacement from its own start / best ground
  displacement from its own start, over the session window. `drone_lead_600s`
  uses its first 600 simulated seconds and is unknown on shorter recordings.
  Zero ground progress gives null.
- `following_fraction`: 1 Hz samples, moving at least 0.05 m/s within 3 m behind
  a moving peer, headings within 30°, for at least 5 consecutive samples.
  Behind means `(follower_position - peer_position) dot peer_velocity < 0`.
  Qualifying time is a union across peers, divided by moving samples.

## Native event measurements

- Goal/local execution/handover terminal phases count reached/failed/cancelled;
  handover acceptance is not a terminal success. Within a session, each `started`
  pairs with the next terminal of the same route/goal identity; a retry of the
  same identity counts as a new attempt. Terminals without an open start are not
  credited and are counted in `unpaired_terminal`. `long_route_success` is reached
  / terminal attempts on routes strictly longer than 10 m; no terminal long-route
  attempts means null.
- `no_path_ratio` is local_plan cycles without a path (no_path, which includes
  the native no-local-target, blocked and waiting_for_map) / local_plan cycles.
  `waiting_for_map_ratio` reports the waiting_for_map share on its own; it stays
  in `no_path_ratio`. Median path length excludes non-path outcomes. Statuses
  are counted verbatim: neither blocked nor waiting_for_map nor no_local_target
  is rewritten to exhaustion.
- `idle_s` is requested exploration without execution. `stopped_s` counts
  execution below 0.05 m/s in bouts of at least 1 s. Motion intervals longer
  than 2 s are unknown, not idle/stopped. `stops_per_100m` divides stop bouts by
  executing distance; zero distance gives null. Gap-limited values are partial
  and have `complete=false`.
- `timing` has count, median, nearest-rank p95 and maximum per native component.
  These are observed event durations, **not Orin qualification**. Missing native
  global timing remains unavailable; free-text timing never substitutes for it.
- `mesh` reports directional pair/channel/counter deltas and per-sim-second
  rates, with drop reasons preserved. A decrease or process restart resets the
  baseline to zero; the first observed snapshot is only a baseline.
- Safety counts consume native safety events. Tilt during identified v2
  execution counts as planner-caused. No instrumented evidence means unknown.

## Archive handling and il3

Tar members are streamed into private numbered temporary spool files, never
extracted under member paths. Epoch geometry symlinks (for example
`geometry -> runs/<run_id>/geometry`) resolve **only in memory**: the target
must be relative, exist in the archive, and normalize inside the same peer's
directory. Absolute/escaping/cross-peer/dangling/cyclic links, hardlinks,
devices, absolute or `..` member paths, duplicate names, missing referenced
members, corrupt gzip/tar, and hash mismatches raise `ValueError`. Disk space
proportional to the archive is required. Loose evidence symlinks are rejected
before trial loaders run.

`--evidence-mode il3` alone enables the historical regression window, inclusive
of seconds 14:20:50 through 14:39:09 UTC on 2026-10-03. Legacy summaries are
normalized to `legacy_plan`, never native events. Pose-count mode excludes zero
poses (which have their own counter). Position logs are sparse (~5 s); the
10 s maximum gap and wall-time persistence are explicitly proxy evidence, not
simulated-time acceptance. It pins 566 ground requests, 222 zero-pose requests,
mode 13 (59), 162 in 11–14, **16** at least 25, 442 drone requests, 332 home
unreachable, largest done frontier count 175, and revisit proxy 69/213 over 70
cells. Drone persistent departure is 66.902 s, versus first exit 25.901 s.
Missing `IL3_EVIDENCE` skips the opt-in test and is not an acceptance pass.

## SubT Finals ground-truth score

`tools/subt_ground_score.py` scores a fleet in world `subt_finals` against the
collision mesh, independent of any map the stack built. It reads
`RUN/recorder/trajectory.csv` (or `RUN/trajectory.csv`) from the exploration
start in the required `RUN/start.json` (`exploration_start_sim_s`, else
`sim_s`) to the exploration's end in `RUN/end.json`, else a legacy
single-robot run's `cmd.jsonl` `gt` rows (robot_0, wall clock) from the first
row:

```bash
python3 tools/subt_ground_score.py sessions/sim-trials/LABEL OLD_RUN \
  --minutes 20 --json /tmp/subt-score.json
```

The six-robot scenario is `configs/6robot_subt_drone.yaml` (alias
`subt_fleet6`: three Bunkers, two Scout Minis and the MGG-planned drone; the
simulation holds at most six robots), and the target is half the reachable
floor in 20 minutes:

```bash
python3 tools/sim_trial.py run --scenario configs/6robot_subt_drone.yaml \
  --odometry drift --minutes 20 --home 600 --label LABEL
```

- Coverage: the union, over every robot (a drone sees the floor from the
  point under it by the same rule), of reachable floor (0.5 m columns, >= 1 m
  headroom, 4-connected to the hangar start with <= 0.3 m steps,
  wall-crossings cut) seen within `--range` (10 m) planar line of sight;
  total and at each whole minute, and the same for the ground robots alone.
- Per robot: the floor it saw, the floor it saw first (its contribution) and
  the share of its coverage another robot had seen before it; distance,
  moving share (>= 0.1 m/s over a 1 s interpolated window), mean moving
  speed, share of moving time >= 1.4 m/s, reverse share (against yaw),
  direction flips/min (>= 0.3 m/s), share of distance during first stays in
  2 m cells, longest stay within 0.5 m, minimum z; stall seconds (stays of
  >= 30 s within 0.5 m, each listed with its place); tips (ground-truth tilt
  >= 25°, one per 2 s burst); seconds stopped (< 0.05 m/s) within 3 m of
  another robot after leaving its start; the adapter's peer yields and
  departure-priority waits from `RUN/logs/*-sim-1.log`.
- Duplicate exploration: for each ordered pair, the metres A drove within 3 m
  of where B had been more than 30 s earlier, outside the hangar and the
  first tunnel (`SHARED_STEM`: x < 19.5, -8.5 <= y < 5.5, up to the first
  junction).
- Home phase (`tools/sim_trial.py --home SECONDS`, after the exploration
  window and apart from it): every robot gets the dashboard's Return Home;
  per robot, whether it ended within 1.0 m of its start pose (a drone landed
  on its pad; 1.0 m is half the 2 m between hangar slots, so the robot is in
  its own slot), the time it took against a bound that grows with the trail
  (30 s plus the trail distance at 0.5 m/s), the distance driven against the
  straight line and its trail distance home at the command (their ratio is
  the path ratio), blocked seconds (until its navigation ended: parked in
  its slot beside another robot is not blocked) and peer yields, the navigation status it
  ended with and when it reported it, and the navigation failure it last
  reported if it did not arrive. The end error is given three ways: by
  ground truth, by the robot's own belief (its distance to its Home goal,
  the home keyframe as its map placed it), and how far from the true start
  pose that keyframe lay. The phase ends
  when every robot is home, when every ground robot still away has reported
  its navigation succeeded or failed for 15 s, or at the timeout.
- Home bench: `python3 tools/subt_home_bench.py run` sends one robot home
  from each location of `configs/subt_home_bench.yaml` (both levels, both
  ramps, the branch ends, past the rubble lane, beyond the mound): it drives
  the robot out pose by pose along a route recorded in the fleet baseline
  (`tools/sim_trial.py --drive-to`, repeated), then sends Return Home;
  `score RUN...` tabulates the Home rows with tips and planner cycle cost.
- `--minutes N` compares runs of different length over the same window from
  the start.
- Mesh: `--mesh`, else `$SWARMDECK_SUBT_FINALS_DIR`, else the argos3 checkout
  under `~/Projects`. The raster builds in seconds (needs `trimesh`, `scipy`)
  and is cached in `~/.cache/swarmdeck/` by mesh hash and model; scoring then
  needs only numpy. Tests: `python3 -m pytest -q
  tests/deployment/test_subt_ground_score.py`.

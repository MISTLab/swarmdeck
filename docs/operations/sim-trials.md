# Full-run simulation trials

`tools/sim_trial.py` runs one full exploration trial without an operator and
scores it. This follows the operator directive for full runs:

- exploration starts automatically;
- the trial lasts at most 20 simulated minutes;
- nothing waits for the operator.

The runner is based on the run-8 tour measurements (`/tmp/mgg-tour/metrics` on
tuf). The metric definitions are unchanged. The planner-grid source moved from
the archival `<peer>/mola` to `<peer>/planning/mola`.

## Running a trial

Run it on the simulation's Docker host, from the checkout whose stack it
launches:

```sh
python3 tools/sim_trial.py run --label tour-on --mgg-tour 1 --mgg-fleet 0
python3 tools/sim_trial.py run --label tour-off --mgg-tour 0 --mgg-fleet 0
python3 tools/sim_trial.py analyze sessions/sim-trials/tour-on sessions/sim-trials/tour-off
```

The host needs Python 3 with NumPy, and the stack's images must already be
built (`--build` lets `sim-up` build them).

`run` goes through these steps:

1. **Launch.** It runs `scripts/sim-up` with `--scenario subt_finals --render
   gpu --odometry fast_livo2 --robot-poses cslam` by default. Each of these has
   a flag of the same name. `--mgg-tour` and `--mgg-fleet` set
   `SWARMDECK_MGG_TOUR` and `SWARMDECK_MGG_FLEET` for the launch. Without the
   flags, the caller's environment and then compose's defaults (tour on, fleet
   off) apply. `--attach` uses the stack that is already running instead. It
   refuses a `--mgg-*` value that differs from what the running MGG container
   has.
2. **Record.** It copies `tools/sim_trial_recorder.py` into the simulation
   container and starts it there. The recorder writes the first
   `/<robot>/ground_truth` message of every tenth of a simulated second
   (10 Hz, the ARGoS bridge's exchange rate, so in practice every message),
   and the `/clock`, under the sim container's `/app/sessions/sim-trials/<label>/recorder`.
3. **Wait.** It waits (`--ready-timeout`, 900 s) until every robot has ground
   truth and `/api/fleet` shows it online, navigation-ready, explore-capable
   and holding mapping authority. From then on it records every robot's
   `/api/fleet` state once a second to `robot_states.jsonl`.
4. **Explore.** It sends the dashboard's fleet-wide `start_explore` over the
   server's `/ws` (from inside the server container). The robots leave the
   staging area in turn, as they do when the operator presses Explore.
   `--per-robot-explore` sends one command per robot instead, as the run-8
   scratch runs did. A drone (a robot with the `flight` capability in the
   parked fleet state) is taken off first, and Explore is sent once it
   reports `flying`; one not flying within 120 s fails the trial. A trial
   that fails or is interrupted after a take-off was sent sends each drone
   the operator's stop, which hovers it (`docs/operations/drone-scout.md`,
   "Live SubT run").
5. **Snapshot.** Every `--snapshot-interval` (60) simulated seconds, a
   throwaway `swarmdeck-mapping:mola-native` container mounts the peer-map
   volume read-only. It copies each robot's coherent planner product (index,
   source, grids whose hashes match the index) and writes the floor-proxy
   points of each component. The fleet state (`/api/fleet`) and the simulation
   clock are saved beside it.
6. **Stop.** After `--minutes` simulated minutes it sends `stop_explore`. The
   default and maximum is 20; the value must be finite and positive, and the
   other timing options are bounded the same way. Periodic snapshots run on a
   worker thread, and each helper container gets `--snapshot-timeout` (120 s)
   before it is removed. So a slow snapshot never delays the stop: a sample
   that finds the previous snapshot still running is skipped and listed in
   `end.json` (`skipped_snapshots`).
   It waits until the products settle: no product index or snapshot changed
   for 5 s, at most 60 s. Then it takes the final snapshot, keeping its raw
   grids, and asks the throttled archival MOLA loop for a current
   `<peer>/mola` (`archive.request`). It records each expected robot's
   snapshot digest at the request, then checks, for up to `--archive-wait`
   (60 s), that every expected robot's archival index was built from that
   snapshot or a newer one. A robot missing from the volume, or an older
   build finishing late, does not count.
7. **Save.** It stops the publishers first: the mapping and `peerN`
   services (`docker stop`), so no worker replaces an index or prunes an
   artifact while the volume is copied. With `--keep-stack` they stay
   stopped. Each container must then be confirmed stopped (`docker inspect`
   `State.Running` is `false`). If any is still running or cannot be found,
   the maps are still archived, best effort, but `maps.json` has `ok: false`
   with the reason (`publishers not stopped: …`), `outcome.json` has
   `completed: false` with that error, and `metrics.json` has
   `complete: false` with `incomplete_reason`. It then saves `peer_maps-<mission>.tgz` (without `.staging*`
   directories). tar runs as root, because the mapping workers write
   root-only epoch files, and the archive is then handed to the host user.
   It checks tar's exit status, and checks every product index in
   the archive: each member it names (`source.json`, every artifact) is
   there, and `source.json` has the index's `source_sha256`, so index and
   source are the same generation. `maps.json` records the settling, the
   archival publication per robot and the archive result (exit status,
   problems); an archive that fails the check is a failed phase in
   `outcome.json`, and the teardown still follows. It also saves every
   project container's `docker logs --timestamps` under `logs/`, and
   `mgg.log`.
8. **Tear down and score.** It tears the stack down with `sim-up --down`,
   `--attach` included; `--keep-stack` keeps it, unless the trial ended
   exceptionally after a drone's take-off. Then it writes `metrics.json`.

Every helper container (snapshot, product state, tar) is named
`sim-trial-<role>-<pid>-<n>`. When its call times out or fails, the runner
force-removes it (`docker rm -f`, at most 30 s), because a timeout kills the
Docker CLI, not necessarily the container, and the stack teardown does not
touch containers outside the compose project.

Steps 7 and 8 run even when the trial fails, whatever failed. Each saving
phase (recorder stop, trajectory copy, publisher stop, maps, logs) is
isolated: a failure is recorded in `outcome.json` and the next phase still
runs, and the teardown runs last in any case. A trial that fails while exploring first sends
`stop_explore`, with `--keep-stack` too, so the robots do not keep driving;
one that fails or is interrupted after a drone's take-off was sent, before
or after Explore, also sends each such drone the operator's stop
(`POST /api/robot/<id>/stop`, phase `stop_drones`, failed when the server
reports it `undelivered`), which hovers it, and then tears the stack down
even with `--keep-stack` ("a launched drone cannot be left unattended",
`teardown_reason` in `outcome.json`).
If the simulation clock stops for 300 wall seconds, the trial fails. Nothing
is pruned.

To stop a trial early, send it SIGINT or SIGTERM (`kill <pid>`): both
interrupt it like a failure, so steps 7 and 8 still run. This also works
for a trial started in the background by a script, which inherits SIGINT as
ignored.

## Run directory

The default run directory is `sessions/sim-trials/<label>` (`--run-dir`
overrides it):

| File | Content |
|---|---|
| `start.json`, `end.json` | Simulated and wall time at the start and at the stop; the mission; the effective parameters; each robot's navigation frame in the world |
| `trajectory.csv` | `sim_s,robot,x,y,z,yaw,wall_s,roll,pitch`, ground truth at up to 10 Hz simulated (the recorder's `--rate-hz`), positions rounded to 0.1 mm and angles (radians) to 1e-5: about 45 KB per robot-minute, 1.8 MB for four robots over 10 minutes. Recordings before sd-run13 are 1 Hz without `roll` and `pitch`, and still read |
| `snapshots/NNNN/` | Per simulated second: `summary.json`; `<robot>/{index.json,source.json.gz,<component>.npy}`; `clock.json`; `fleet.json`. The final snapshot also has `<component>.sdpg.gz` |
| `peer_maps-<mission>.tgz` | The peer-map volume at the end |
| `maps.json` | Product settling, archival publication per robot, the archive's exit status and coherence problems, and whether it is complete |
| `logs/*.log`, `mgg.log` | Container logs, with Docker timestamps |
| `robot_states.jsonl` | Every robot's `/api/fleet` state once a second from readiness to the end: `t` (wall seconds since the first), `sim_s`, `robot_id`, `online`, `live_mapping`, `pose`, `navigation_transform`, `home_pose`, `flight`, `peer_slam`, `exploration_status`, `nav_status`; `scripts/drone_run_report.py judge` reads it |
| `commands.jsonl`, `*.log` | Explore and take-off commands sent, launch, recorder, snapshot and teardown output |
| `outcome.json` | `completed`, the error that ended the trial, and each cleanup phase: `ok` or `failed: …` |
| `metrics.json` | The metrics below |

## Metrics

| Metric | Definition |
|---|---|
| `coverage` | Per snapshot: the distinct 0.2 m world XY columns of the floor proxy, in cells and m². A planner-grid surface cell is floor when the two voxels above it are observed free. |
| `redriven_m` | Scored, like `stuck_robot_minutes`, on each robot's first sample of every simulated second, the 1 Hz track earlier trials recorded, so the values stay comparable. Metres driven where the segment's end lies within 2 m (3-D) of where any robot, the same one included, drove more than 60 s earlier |
| `stuck_robot_minutes` | Simulated minutes, summed over robots, during which a robot stayed within 0.5 m of where it was at the start of that minute. Each robot's minutes start at its own departure (`per_robot.<robot>.departure_s`, its first MGG `local_request` event), so the staggered fleet release is not counted; a robot never released keeps the trial's clock. Only whole minutes of the trial count, with at least 48 samples and no gap over 5 s, so a partial tail or a recording gap adds nothing. It includes a robot that finished or was stopped. |
| `tilt_trips` | Each adapter tilt trip: robot, simulated time, `limit`/`rising`/`terminal` (the tilt guard's) or `tilted_recovery` (a failure with roll or pitch above 8°, whose trip zone the adapter records too), and the ground-truth position at that time. Logs from before the `tilted recovery (roll …)` line count its `skipping wedge escape: roll or pitch exceeds 8°` line instead |
| `coverage_target_count` | Ground coverage targets MGG's global planner took once a local planner found no gain: its `coverage target (x, y): …` lines (see `mgg-exploration.md`); `coverage_targets` has per robot `taken` and `ended` (each `coverage target (x, y) ended: <reason>` reason and its count) |
| `yield_count`, `priority_wait_count`, `reservation_invalidation_count` | The adapter's peer yields, departure-priority waits and reservations invalidated by a material map correction; `adapter_events` has them per robot |
| `no_map_refusal_count` | MGG `plan request refused: no map` lines (`no_map_refusals` per robot). MGG throttles that warning to one per 5 s per robot, so this is a lower bound |
| `cslam_gate` | The C-SLAM inter-robot gate's decisions (`first_link`, `admitted`, `refused`, `pcm_admitted`) in the trial's last `Inter-robot gate pre-solve` line: every solve re-decides every candidate |
| `planning` | Per MGG planning stage, `fleet` and `per_robot` `count`, `p50_ms`, `p95_ms`, `max_ms` (wall milliseconds, as MGG times them): `local_plan` (`local_plan` `duration_ms`, one local planning cycle, every 0.5 s wall), `local_inputs` (`local_plan` `input_callbacks_ms`: the local planner node's input callbacks since its previous cycle, on the same thread; MGG `fleet-inputcost` on), `local_period` (`duration_ms` + `input_callbacks_ms`: that thread's work per 0.5 s period), `coverage_select` (`coverage_progress` `select_ms`, the 1 Hz ground target selection; not the drone's), `drone_goal` (`drone_goal` `answer_ms`, the drone's 1 Hz planning cycle), `selector_cycle` (`duration_ms`, when MGG sends it) and `map_install` (`mapping_age` `authority_to_mgg_age_s`: heartbeat to grid installed, on the map's worker) |

The one-line summary also names the coverage targets, yields, priority waits,
reservation invalidations, no-map refusals, the gate's refused and admitted
counts and each planning stage's fleet-wide p50 / p95.

Logs are windowed to the trial's wall time. Log time is converted to
simulated time through the recorder's samples, which follow a changing
real-time factor. An unstamped event in a recorder clock gap (over 2 s of wall
time between samples) or across a clock rewind has no simulated time: the
exploration score is then left out as `exploration_v2.unavailable` with the
reason, the rest of `metrics.json` is still written, and the summary says
`exploration score UNAVAILABLE (...): rerun`.

The world placement of each robot's grid is world ← navigation ← component:

- world ← navigation is computed once from the parked robot's ground truth and
  its navigation-frame pose at the start. `/api/fleet` shows an unmerged
  robot's pose in the dashboard's shared frame, so the runner first undoes
  the `navigation_transform` the server reports with it;
- navigation ← component is the robot's live `T_component_navigation` at each
  snapshot.

Only the robot's current component is placed. Each coverage sample lists the
robots placed (`placed_robots`) and, in `unplaced_robots`, every other robot
with the reason: the fleet read failed, the robot or its
`T_component_navigation` is missing from the fleet state, it has no start
calibration, or its current component is not in the snapshot. A placed robot
with no floor points is a legitimate zero. Odometry drift after the start is
not corrected, so with `--odometry drift` the columns spread over time.

The final snapshot is required. When its helper failed, it lacks an expected
robot's product, or any expected robot could not be placed,
`end.json` or `metrics.json` names the error, `metrics.json` has
`complete: false`, `coverage_stale: true`, `final_snapshot_error` and the
snapshot the last coverage really comes from (`final_coverage_snapshot`), the
summary line says `STALE`, and `run` exits with status 1. `analyze`
re-checks the same on saved runs.

`analyze` with several run directories also writes `paired-coverage.json` next
to them. It holds each run's coverage as a fraction of the union of all their
final coverage, the denominator the run-8 tour comparison used.

The metric functions are tested in `tests/deployment/test_sim_trial.py`.

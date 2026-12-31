# Orin exploration replay (C5)

Replays one robot's recorded inputs through the planning runners and measures
their cycle time on an Orin. Timing is qualified on an Orin only; x86 numbers
are never scaled or accepted.

```bash
# Bundle (Task 6b exporter), on any host:
python3 tools/replay_bundle.py RUN --robot robot_0 --output "$REPLAY"
# On an authorized Orin, MGG built there:
python3 tools/orin_replay.py --manifest "$REPLAY/manifest.json" \
  --runner local="$MGG_WS/install/mgg_ros/lib/mgg_ros/mgg_local_replay" \
  --output "$REPLAY/orin-local.json" --require-orin
```

`--runner NAME=EXE` gives one executable path, never split. A runner that
needs arguments takes a JSON argv list:
`--runner 'legacy=["EXE", "--map-product", "DIR"]'`. Runners are run as argv
lists, never through a shell. `--repetitions N` defaults to 30; fewer never
qualify.

## Protocol

**Manifest v1** (`manifest.json`, written by `tools/replay_bundle.py`):
`{version: 1, run, robot, robot_type, architecture, session_id, inputs: [{path,
sha256, kind: "bag"|"events"|"map_product"}], config, scenarios: [{tag,
start_s, end_s, session_id}], git: {swarmdeck, mgg}}`. Input paths are
relative to the manifest's directory and must stay inside it: no absolute
path, no `..`, and no symlink on the way, a symlinked directory included. Each
input must be a regular file whose SHA-256 matches. The orchestrator and the
runners refuse a bundle whose inputs escape, are missing, or were altered.

**Runner CLI:** `<runner> --manifest FILE --component <name> --output FILE`,
exit 0 on success. A missing input exits non-zero with a message naming it.
The runner never writes zero records in place of missing inputs.

**Cycle record** (one JSON object per line):
`{component, measured_scope, session_id, input_seq, sim_s, map_revision,
duration_ms, complete, status, output_digest}`.

- `measured_scope` is required and non-empty. It names what `duration_ms`
  covers, for example `"update+select"`. It is the same for every cycle.
- `input_seq` is the 0-based line in `events.jsonl` of the event that drove the
  cycle.
- `sim_s` is the cycle's replay time in simulated seconds.
- `map_revision` is an integer, or null.
- `duration_ms` is the cycle only. Loading and deserialization never count.
- `complete` is false when the cycle did not do the full measured work. A
  baseline cycle is always false. For the interruptible selector this reports
  pending work, not a qualification failure: budget-limited cycles still count
  toward timing, including `max_ms`.
- `output_digest` is a hex digest of the cycle's output, or null.

The local runner additionally emits diagnostic timing fields (milliseconds):
`input_callbacks_ms`, `core_plan_ms`, and `replay_overhead_ms` sum to
`duration_ms`. Input callbacks include active scan/map updates, odometry,
guidance and feedback processing since the preceding recorded cycle; global
exploration target search does not run in this replay.

Within `core_plan_ms`, `phase_ms` partitions `ground`, `lattice`, `dijkstra`,
`certification`, and `other`. Lattice includes exact-goal linking;
certification includes retained-prefix and candidate certificates. Other
includes setup, routing/turn checks and bookkeeping. Ground rechecks performed
inside input callbacks remain in `input_callbacks_ms`, not `phase_ms.ground`.
`counts` reports lattice vertices/edges and certificate calls/poses. Deadline
interruption retains time already spent. These fields do not change the
qualification total or deterministic output digest. Stage percentiles are
independent and must not be added; use sums of stage durations for time shares.

For grid-construction diagnosis, append `--profile-grid` to the local runner
command (or its JSON argv in `--runner`). This is off by default, including in
live planning. `grid_work_inclusive.enabled` distinguishes disabled counters
from a measured zero. When enabled, the object records calls/time for ground
projection, edge/body/footprint checks, ground-ahead checks, clearance, cell
prechecks, and the local edge-admission callback, plus cache hits and retry/nudge
counts. The callback's pending-map and refused-terrain checks are nested within
its total. Ground rays, projection and edge-check subphases also overlap: these
are **inclusive, nonadditive** diagnostics, unlike `phase_ms`.

`build_total` includes setup/sorting; `build_after_column_sort` is the existing
inner lattice timer. `goal_link_total` measures the separate exact-goal connector.
Detailed profiling ends before Dijkstra and path certification, and records
partial work on cancellation. Extra clock reads can affect deadline-limited
work, so use the ordinary replay for headline timing and detailed mode to locate
costs. Neither mode changes the search policy or safety checks.

**Summary** (the last line):
`{summary: true, component, load_ms, cycles, failures, runner_version}`.
`load_ms` covers loading and deserialization. `cycles` must equal the number
of records.

Any protocol violation raises `ValueError` in the orchestrator, for example
a record without `measured_scope` or `sim_s`, or a wrong cycle count.

## Report

The report has one entry per component in `components`:

- `status`: one of
  - `measured`;
  - `unavailable`: no runner was given;
  - `failed`: the runner did not start, exited non-zero or wrote no output;
  - `not_run`: `--require-orin` on another host.
- `count`, `median_ms` (the middle value, or the mean of the middle two),
  `p95_ms` (nearest rank) and `max_ms`, over every cycle of every repetition.
  Selector bookends (`pre_session` and `unfinished`) are excluded. These
  statistics are null when nothing was measured.
- `load_ms`, given separately from the cycle timing.
- `scenarios`: the same statistics per manifest window. A cycle belongs to a
  window when its `sim_s` lies in `[start_s, end_s]` and its `session_id`
  matches the window's. Cold and steady windows are therefore reported
  separately. `repetitions` counts the repetitions that had a cycle in the
  window.
- `qualified` and `reasons`: the component's own verdict. A host that does
  not qualify is a reason for every component, so no component qualifies off
  an Orin.
- `measured_scope`, `runner_version`, `outputs` (the raw JSONL of each
  repetition, under `<output stem>-runs/`) and `build`. `build` holds the
  runner's `CMakeCache.txt` flags, or null with a reason.

The top-level `p95_ms`, `median_ms` and `max_ms` are those of the component
the robot type requires (`component`).

`host` records:

- `board` from `/proc/device-tree/model`;
- `kernel`;
- `machine`;
- `governor` from cpufreq;
- `power_mode` from `/var/lib/nvpmodel/status`;
- `temperature_c` and `temperature_end_c` from the thermal zones.

An unreadable board, kernel, governor or power mode is null, with a reason in
`host.reasons`, and leaves the report unqualified. `inputs` lists the verified
input hashes. `git` holds:

- `bundle` and `bundle_reasons`: the manifest's `git` and the exporter's
  `git_reasons` for any null in it;
- `orchestrator_swarmdeck`: this checkout's revision, or null;
- `runner_versions`: each runner's protocol version (`runner_version`);
- `runner_build_sha`: null, with the reason in `reasons`, because runners do
  not report the revision they were built from. Record the MGG checkout of
  `$MGG_WS` alongside the report.

## Qualification

`qualified` is true only when all of the following hold:

- the host is an Orin: `board` contains `Orin` and `machine` is `aarch64`;
- its board, kernel, governor and power mode are readable;
- the manifest has `cold` and `steady` windows;
- every required component meets every condition below.

The required components are:

| Robot type | Required component | Budget |
|---|---|---|
| ground | `local` | `p95_ms` ≤ 300 |
| aerial | `selector` | `max_ms` ≤ 100 |

Each required component must:

- be `measured`, over at least 30 repetitions;
- have no runner failures and at least one measured cycle;
- for components other than `selector`, have only `complete` cycles;
- for `selector`, include **every measured cycle**, budget-limited ones included,
  in `max_ms ≤ 100`. Report `incomplete_cycles` (measured cycles with
  `complete=false`) and `incomplete_share` (their fraction of measured cycles,
  or null with no measured cycles). These are an **upper bound** on
  budget-limited cycles: readiness waits for odometry or scans also report
  incomplete work. They do not disqualify the interruptible selector;
- exclude selector records marked `pre_session: true` or `unfinished: true`
  from both the completeness gate and all timing/window statistics. They are
  bag-accounting bookends, not selector cycles. Report their counts separately
  in `excluded_records`. They cannot supply a missing window's evidence;
- meet its budget over all cycles, and in every window;
- have cycles in every window in at least 30 repetitions.

Budgets are inclusive. A missing runner, a failed runner, a non-selector incomplete cycle,
an uncovered window or an x86 host leaves `qualified` false, and `reasons`
says why. `legacy` is a baseline and never qualifies. Phase 2's `global` has
no budget yet. With `--require-orin`, a non-Orin host runs no runner, and the
CLI exits 1 unless the report qualified.

## Runners

| Component | Runner | Owner |
|---|---|---|
| `legacy` | `mgg_exploration_replay` (`mgg_map_octomap`, `BUILD_TESTING`) | p0 Task 8 |
| `local` | `mgg_local_replay` | p1a |
| `selector` | `mgg_selector_replay` | p1b |
| `global` | phase 2 | phase 2 |

### Legacy baseline: `mgg_exploration_replay`

```bash
python3 tools/orin_replay.py --manifest "$REPLAY/manifest.json" \
  --runner 'legacy=["'"$MGG_WS"'/build/mgg_map_octomap/mgg_exploration_replay",
    "--map-product", "'"$PRODUCT"'", "--legacy-config", "'"$REPLAY"'/legacy.json"]' \
  --output "$REPLAY/orin-legacy.json" --require-orin
```

For each `local_request` of the manifest's robot, in its recorded line order,
the runner plans today's exploration lattice at the request's `pose`
`{x, y, z, yaw}`. It uses `nav_bench::run` on a MOLA planning product, and
replays ground robots only. Like the planner node for every exploration
request, it plans each lattice from scratch, so nothing survives a new
session or a map change. `ExplorationReplay.ColdResetAndWholeWindowInvalidation`
checks this: after a wall goes up inside the window, a runner that planned on
the old map gives exactly the cold lattices, with none of the edges the wall
invalidated.

Each record has:

- `measured_scope: "legacy_lattice"`;
- `complete: false`;
- `status`: `lattice`, `deadline`, `no_lattice` or `interrupted`;
- `output_digest`: the SHA-256 of the lattice's sorted edge endpoints, in
  millimetres;
- `map_revision`: the product's graph revision.

`load_ms` covers manifest verification, event parsing and the product load.
The output is written only when every request was planned. A request that
throws fails the run, naming the request, instead of recording a timing it
does not have.

The runner needs two inputs that `tools/replay_bundle.py` does not export:

- **The map:** either `map_product` inputs (files under `<root>/mola/` in the
  bundle) or `--map-product DIR`, a peer root holding `mola/`. The inputs must
  include every file the load reads: `mola/source.json`, `mola/index.json`
  and each planner grid the index names. They are hashed again after the
  load, so a file that changed in between fails the run.
- **The parameters:** either the manifest's `config.legacy` or
  `--legacy-config FILE`. Both have the same JSON shape.

Giving an input both ways is an error, and so is giving it neither. An input
given by option is outside the manifest's hashes, but the report keeps the
runner's argv.

`config.legacy` overlays Botman's deployed parameters (`botmanPlanning`,
`botmanRobot`, `botmanGrid`). `{}` means Botman's parameters unchanged. Any
key not listed here is an error:

- `planning`:
  - `edge_length_min`, `edge_length_max`, `edge_overshoot`;
  - `num_vertices_max`, `num_edges_max`, `num_loops_cutoff`, `num_loops_max`;
  - `nearest_range`, `nearest_range_z`, `nearest_range_min`,
    `nearest_range_max`;
  - `max_ground_height`, `max_step_height`, `max_inclination`;
  - `max_footprint_tilt`, `max_footprint_step`;
  - `path_clearance_margin`, `path_interpolation_distance`.
- `robot`: `size`, `size_extension`, `physical_size` and
  `physical_center_offset`, each `[x, y, z]`.
- `grid`: `min_val`, `max_val` and `resolution`, each `[x, y, z]`.
- `request`: `allow_unknown_body`, `request_budget_ms`, `lattice_budget_ms`
  and `sensor_height` (null for none).
- `map`: `snapshot_ttl_sec` and `max_load_time_ms`.

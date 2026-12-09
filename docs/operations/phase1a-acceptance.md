# Phase 1a acceptance evidence

Run from the P1a checkout after collecting the three prescribed 15-minute
`configs/5robot_subt_drone_v2.yaml` trials. Save each native
`tools/exploration_score.py` report inside its run archive:

```bash
python3 tools/phase1a_acceptance.py \
  --scores RUN1/phase1a-score.json RUN2/phase1a-score.json RUN3/phase1a-score.json \
  --replays REPLAY/robot_*/orin-local.json \
  --qualification qualification.json --output phase1a-acceptance.json
```

Exit 0 means the supplied evidence passes; exit 1 writes rejection reasons.
The checker never deploys, changes image pins, or removes legacy execution.
Supervisor acceptance remains separate.

Scores retain their existing schema. The CLI also reads sibling `start.json`,
`end.json` and `commands.jsonl`: three distinct archive directory names, the v2
scenario, four ground robots plus one drone, at least 900 simulated seconds
between the actual `start_explore` and `stop_explore` command boundaries, and no
recorded teleoperation. Both exploration audit entries are required and their
wall timestamps must map to the recorded simulator clock. Preparation and drone
takeoff do not count. For example, a trial parked at simulation time 10 s,
starting exploration at 310 s, must stop exploration at or after 1210 s;
stopping at 910 s supplies only 600 s and fails. Preserve the full native
command audit, including server-observed drive stream boundaries. The runner
records `exploration_start_sim_s` separately from the initial parked timestamp.
Each robot's actual active duration is reported separately; the departure queue
does not imply that all robots were active for the full 900 s.

Every ground robot's identified session in every run must have complete,
measured metrics: no-path ratio ≤0.05, long-route success ≥0.8, stops/100 m ≤2,
and zero planner tilt trips. Missing values, proxy metrics and unattributed
sessions fail. Median path length is copied to diagnostics without a threshold.
Fleet averages cannot compensate for a failed session.

Use the native `tools/orin_replay.py --require-orin` reports. All four ground
robots must have qualified local replay from one of the scored runs. Each
report, including cold/steady windows, needs at least 30 repetitions, complete
cycles and local p95 ≤300 ms on Orin. Extra failing reports also fail the gate.
This checker consumes reports; it does not rerun the scorer or raw replay.

The only new evidence format is `qualification.json`, an operator measurement
summary for facts the run/replay archives do not supply. It contains a
`platforms` object with **bunker, scout_mini, spot, botman and aslan** entries.
Each entry has this shape (replace every null with a measured value):

```json
{
  "controller": {
    "plugin": "nav2_mppi_controller::MPPIController",
    "host": {"board": "NVIDIA Jetson Orin", "machine": "aarch64"},
    "rate_hz": 20,
    "missed_rate_warnings": null,
    "failures": null,
    "mean_cpu_percent": null,
    "p95_cpu_percent": null,
    "evidence": "measurements/controller.csv"
  },
  "braking": {
    "forward": {
      "tested_speed_mps": null,
      "deceleration_mps2": null,
      "latency_s": null,
      "measured_stop_m": null,
      "bound_m": null,
      "overshoot": null,
      "evidence": "measurements/forward.csv"
    },
    "reverse": {
      "tested_speed_mps": null,
      "deceleration_mps2": null,
      "latency_s": null,
      "measured_stop_m": null,
      "bound_m": null,
      "overshoot": null,
      "evidence": "measurements/reverse.csv"
    }
  }
}
```

CPU percentages are of one Orin core: mean ≤60%, p95 ≤100%, at 20 Hz with
zero missed-rate warnings and zero failures. No RPP substitution qualifies.
Braking tests must reach the configured speed limits: forward/reverse
magnitudes 0.6/0.15 m/s for simulated platforms and 0.4/0.2 m/s for botman/aslan.
Record positive deceleration and nonnegative end-to-end latency, using the
same bounds configured in the motion fence. `bound_m` must match
`v*v/(2*a) + v*latency_s + 0.05` within 1e-6; the measured stopping distance
must not exceed it, and `overshoot` must be false. Cite raw measurement files
relative to `qualification.json` (absolute paths also work); the CLI rejects
missing or empty files. The operator remains responsible for the measurement
method, configured-bound correspondence, and the summary's accuracy.

For Python callers, `load_score(path)` adds the native archive context under
`_run`; pass those scores, native replay dictionaries and the qualification
dictionary to `check_phase1a`. `load_qualification(path)` also validates the
referenced artifact files. The dictionary-only check does not access files.


## Botman diagnostic — 2026-10-05

The offline ARM build and one replay of production snapshot `b2a6730` completed
on Botman's AGX Orin. A historical LiDAR-only recording was truncated to
90 simulated seconds and its clouds reduced to 2 Hz; this is **diagnostic,
not qualification**. The isolated replay used two CPUs and 8 GiB, with the
existing robot stack unchanged. Across 85 cycles: median 221.5 ms, p95
359.5 ms, maximum 363.4 ms; only 21 cycles reported complete checks. This
fails the 300 ms timing and completeness gates. No hardware motion was issued.

The 300 ms search allowance is separate from up to two 20 ms ground-recheck
slices; replay also counts preceding input callbacks. Lattice construction
has a 170 ms cap, and 47 returned paths still had incomplete lattice work.
Profile callback/map work, ground checks, lattice construction, and
Dijkstra/certification separately before changing budgets. Full native records,
source hashes, and host conditions are retained on Botman under
`/ssd/p1a-offline-bench-20261005/`; `diagnostic-summary.json` records the failed
performance gates explicitly. The later blind-start correction is not part
of this baseline.


### Repeat without the robot stack — 2026-10-06

After the operator-authorized teardown, three repeats of the same `b2a6730`
baseline and diagnostic slice had p95 **351.52, 350.34, and 351.54 ms**;
26, 27, and 27 of 85 cycles completed all checks. No CPU quota or affinity
limit was set, and every run recorded zero throttled periods/time. The
combined p95 was 351.54 ms, versus 359.48 ms with the stack running.
Removing competing containers therefore did not resolve the timing failure.

Before/after snapshots showed no running containers. Measured idle host CPU
was 0.75% across 12 cores over two seconds; during the replays it averaged
9.75%. The low-load `robot_reset_supervisor` system service remained because
stopping it required administrator credentials. Power/governor settings were
unchanged; CPU temperature was 46.47–46.75 °C. Native records, per-run cgroup
counters and interval host CPU measurements are in
`/ssd/p1a-offline-bench-20261005/cleanhost-20261006/summary.json` and its sibling
files. These remain diagnostic runs, not acceptance qualification.


### Stage profile — 2026-10-06

Three instrumented repeats of `e96f374` produced 255 cycles: median 202.88 ms,
p95 348.37 ms, maximum 353.85 ms. There were 75 complete cycles, 177 with
budget-limited or partial lattice work, and three waiting for guidance.
CPU quota was unlimited, throttled time was zero, and before/after container
inventories were empty. The build and replays ran sequentially.

| Stage | Mean per cycle | Share of total time | Independent stage p95 |
| --- | ---: | ---: | ---: |
| Grid construction and goal connection | 117.708 ms | 53.29% | 171.541 ms |
| Input callbacks | 73.950 ms | 33.48% | 134.407 ms |
| Path certification | 12.708 ms | 5.75% | 38.445 ms |
| Ground recheck | 11.286 ms | 5.11% | 20.347 ms |
| Other core work | 5.062 ms | 2.29% | 9.576 ms |
| Dijkstra | 0.136 ms | 0.06% | 0.258 ms |
| Replay overhead | 0.010 ms | <0.01% | 0.032 ms |

Means and shares include all 255 cycles, with exclusive stage times checked
against each cycle's total. Stage percentiles are separate distributions;
they must not be added. Grid construction and callbacks account for 86.77%
of measured time. The callback bucket is not yet split by sensor, odometry,
guidance, feedback, or internal work type. Dijkstra is not the bottleneck.

The same diagnostic input and parameters were used. This source also includes
the blind-start correction missing from `b2a6730`, so the timing difference
is not an isolated measure of instrumentation overhead or an optimization
speedup. Qualification still fails timing and completeness. Source/input
hashes, raw per-cycle records, complete/incomplete breakdowns, work counts,
and CPU counters are retained under
`/ssd/p1a-offline-bench-20261005/profile-20261006/summary.json` and its sibling
files. The original source, build, and install artifacts remain separately
preserved under `baseline-mgg`.


### Grid construction drilldown — 2026-10-06

Three repeats of `b219f98` with native `--profile-grid` produced 255 cycles:
median 207.88 ms, p95 352.71 ms, maximum 358.12 ms; 79 complete, 173 with
budget-limited or partial lattice work, and three waiting for guidance.
The same input, parameters, unlimited CPU quota, 8 GiB memory limit and
network isolation were used. Native row validation and timing containment
checks passed. All runs exited successfully with zero CPU throttling;
container inventories were empty before and after. Idle host CPU was 0.50%
over two seconds, and CPU temperature was 44.97–45.28 °C. The reset supervisor
remained; power and governor settings were unchanged.

These detailed buckets are **inclusive and overlapping**. Do not add their
times or percentages. Means and call counts below include all 255 cycles.

| Detailed grid work | Mean time per cycle | Mean calls per cycle |
| --- | ---: | ---: |
| Grid build, including setup | 119.361 ms | 0.99 |
| Build after column sorting | 119.253 ms | 0.99 |
| Goal connection | 0.496 ms | 0.99 |
| Edge checks | 59.633 ms | 739.86 |
| Clearance | 23.919 ms | 519.68 |
| Body sweeps | 20.870 ms | 743.20 |
| Ground ahead | 19.039 ms | 633.00 |
| Edge admissibility callbacks | 18.145 ms | 731.44 |
| Pending-ground queries within admissibility | 16.574 ms | 731.48 |
| Ground rays | 13.955 ms | 13,121.74 |
| Footprint groups | 12.476 ms | 669.58 |
| Ground projection | 7.754 ms | 6,490.34 |
| Cell prechecks | 3.653 ms | 985.05 |
| Cross slope | 2.397 ms | 669.58 |
| Refused-footprint queries within admissibility | 1.242 ms | 2,166.69 |

Post-sort work accounts for 99.91% of grid build time; setup and sorting are
small. Pending-ground queries account for 91.34% of admissibility callback
time. Edge checks occupy 49.75% of the lattice phase, with overlapping
geometry checks inside them. Dijkstra remains small at 0.137 ms mean and
0.258 ms p95. These measurements point to repeated geometry and ground
queries as optimization candidates; no optimization was applied here.

Mean cache-hit counts per cycle were 4,142 projection, 203 edge, 809
footprint, 1,260 ground-ahead and 354 precheck hits. These are raw counts,
not cache-hit rates: footprint and ground-ahead calls group several queries,
and edge calls include cases ineligible for caching. There were also 201
nudges, 156 alternate parents and 3.72 retries per cycle; 126 cycles recorded
an exhausted grid budget.

Detailed clock sampling can change deadline outcomes. The top-level-only
`e96f374` profile had median 202.88 ms, p95 348.37 ms and 75 complete cycles;
the drilldown should therefore guide hotspot selection, not be treated as
an exact estimate of uninstrumented component cost. Timing and completeness
still fail qualification, and the historical decimated LiDAR-only workload
remains diagnostic. Source/input hashes, raw rows, independent component
percentiles, complete/incomplete breakdowns and host/cgroup evidence are in
`/ssd/p1a-offline-bench-20261005/grid-profile-20261006/summary.json` and its
sibling files. The earlier top-level-only source/build remains preserved in
`stage-profile-mgg-e96f374`.

Concrete follow-up from the measured grid drilldown:

- `GroundLayer::pending(region)` scans the column vector for each query. Use
  spatially bounded dependency lookup while preserving the same withdrawal
  semantics; the 731 queries per cycle cost 16.57 ms in this recording.
- `GroundProjection::clearanceCost` scans nearby cells to assign a soft edge
  preference, separate from hard collision/support checks. Cache or precompute
  this preference (or explicitly simplify local edge weighting); it costs
  23.92 ms per cycle.
- Reuse unchanged certified local geometry across builds. About 740 full edge
  checks and 13,122 ground rays per cycle remain despite existing caches. Edge
  validation includes body sweeps, forward support and footprint-plane checks;
  retain their safety rules while avoiding repeated queries. Cache invalidation
  and root exceptions need separate validation before changing reuse policy.

These are follow-up changes, not optimizations already implemented. The
instrumentation commit is `b219f98`; all 1,263 native tests pass (four skipped).


### Pending-query and duplicate-edge optimization — 2026-10-06

Commit `0a8b003` bounds pending-ground lookup to relevant grid cells and avoids
revalidating/reinserting the selected parent edge when the grid-owned edge
cost is symmetric. Custom directional callbacks retain their original path.
The native suite reported 1,271 tests, zero failures and four skipped. The isolated ARM build
passed; all six optimized replays exited successfully. No planner budget,
input, parameter, CPU quota, governor or power setting changed.

For the headline comparison, three new `b219f98` baseline repeats and three
optimized repeats both disabled detailed grid profiling (255 cycles each).

| Measure | Baseline | Optimized |
| --- | ---: | ---: |
| Median cycle | 209.00 ms | 195.31 ms |
| Mean cycle | 228.05 ms | 214.88 ms |
| p95 cycle | 355.24 ms | 350.70 ms |
| Complete cycles | 76 / 255 | 162 / 255 |
| Mean lattice vertices | 149.05 | 154.54 |
| Mean reported lattice edges | 376.24 | 387.48 |

Mean time fell 5.78% while mean vertex count rose 3.69%. The parent-edge fix
also removes duplicate adjacency and edge accounting, so raw edge count alone
is not a valid measure of explored work. Optimized per-run p95 values were
335.16, 352.00 and 353.14 ms, with 66, 46 and 50 complete cycles. Tail latency
remains variable and above 300 ms; incomplete cycles remain.

The separate matched comparison with detailed profiling enabled identifies
where work changed (255 cycles per version):

| Inclusive bucket | Mean ms/cycle, before → after | Calls/cycle, before → after | Pooled μs/call, before → after |
| --- | ---: | ---: | ---: |
| Pending-ground queries | 16.574 → 3.077 | 731.48 → 646.75 | 22.659 → 4.758 |
| Edge checks | 59.633 → 62.787 | 739.86 → 698.46 | 80.600 → 89.893 |
| Clearance | 23.919 → 19.535 | 519.68 → 384.28 | 46.027 → 50.835 |

These buckets overlap and must not be summed. Pooled cost divides total time
by total calls; changed query locations and more completed work affect that
cost. Pending lookup became cheaper per call. Clearance consumed less time
through fewer calls, without demonstrating a cheaper individual call. Grid
build mean fell from 119.361 to 108.681 ms; complete cycles rose from 79 to
171 and exhausted grid budgets fell from 126 to 33. Input callbacks still
consume 75.131 ms per cycle (35.22% of total) in the detailed run; this bucket
has not been separated into map, sensor, odometry and other callback work.

Every run recorded zero CPU throttling. Before/after container inventories
were empty; the low-load reset supervisor remained. The same historical
90-second, 2 Hz LiDAR-only slice remains diagnostic, not qualification.
Matched raw records, source/input hashes, native test output, host/cgroup
measurements and summaries are preserved locally under
`_lanes/p1a-optimization-20261006/` and on Botman under
`/ssd/p1a-offline-bench-20261005/`. `optimization-comparison.json` links the
headline and detailed comparisons. The preserved `b219f98` source/build is
`grid-profile-mgg-b219f98`. No robot stack was restarted.


### Clean-ground early exit: final matched comparison — 2026-10-06

Commit `510b0bd` maintains an exact pending-ground count and skips ground
rechecking, including commitment preparation, when that count is zero.
Dirty-ground behavior remains covered by the native suite: 1,274 tests,
zero failures, four skipped. The ARM build passed.

**Background-load correction:** the reset supervisor spawned short-lived
`robot_reset.py claim` containers approximately every 30 seconds. Empty
before/after inventories in earlier measurements did not exclude these
probes. Earlier probe-background comparisons remain exploratory and are
superseded by the final matched measurements below; they are not evidence
for this change's speedup. After the operator stopped the service, it was
verified inactive before and after the complete 187-second measurement
window. Docker events recorded no supervisor probes or other competing
container starts.

Three baseline (`0a8b003`) and three candidate (`510b0bd`) headline replays
used the same input, parameters and budgets, with detailed profiling disabled.
The preserved baseline was mounted read-only. No CPU quota was imposed;
all runs exited successfully with zero throttling. Each version contributed
255 validated cycles.

| Measure | Baseline | Clean-ground early exit |
| --- | ---: | ---: |
| Median cycle | 191.57 ms | 184.44 ms |
| Mean cycle | 206.63 ms | 197.95 ms |
| p95 cycle | 335.20 ms | 320.34 ms |
| Mean input callbacks | 74.823 ms | 71.183 ms |
| Mean core planning | 131.799 ms | 126.758 ms |
| Complete cycles | 197 / 255 | 198 / 255 |
| Mean lattice vertices | 151.69 | 151.19 |

Candidate per-run p95 values were 320.32, 320.11 and 320.44 ms, with 66
complete cycles each. Vertex counts were nearly unchanged (−0.33%). The
300 ms timing gate and full-completeness requirement still fail.

A separate paired stationary diagnostic measured only unchanged
`LocalPlanningCore::onOdometry` calls after synthetic corridor scans settled
the ground. Setup and pending/map checks were outside timing. Across three
pairs of 1,000 calls, baseline means were 846–876 μs versus 0.176–0.180 μs
for the candidate, near clock granularity. This demonstrates removal of
roughly 0.85 ms of clean-callback overhead, not a comparable whole-planner
speedup. Docker events confirmed no probe overlap.

Final raw rows, hashes, native test output, microbenchmark source/binary
hashes and the full event audit are in `_lanes/p1a-clean-ground-20261006/`;
`clean-final-comparison.json` is the combined summary. Copies remain under
Botman's `/ssd/p1a-offline-bench-20261005/`. Earlier probe-background data
is retained separately. The historical 90-second, 2 Hz LiDAR-only input
remains diagnostic; no depth or full exploration qualification is claimed.
At completion the supervisor was inactive and no containers were running.


### Callback profile and measured arithmetic optimizations — 2026-10-06

Opt-in profiler `47d193c` separated callback work across 255 replay cycles.
Scan insertion averaged 41.585 ms per cycle (58.93% of callback time), and
ground repair 24.068 ms (34.11%). Withdrawal and retained-path checks were
2.279 and 2.087 ms; preparation and decoding were each below 0.3 ms. These
phases are disjoint. Callback-type timings are an alternative inclusive
breakdown and must not be added to them.

A repair-cache/ray-stop trial was rejected: repair rose to 34.846 ms per
cycle, while insertion remained 41.666 ms. Both changes were removed.
The accepted ring-index change `d624002` instead avoids repeated modulo
operations when marking scan cells. Its matched headline p95 fell from
319.09 to 314.92 ms, with 198 complete cycles in both versions and nearly
identical vertex counts. Detailed insertion time fell about 5%; overall
detailed timings varied, so headline measurements were used for acceptance
of this small optimization.

The subsequent `e8b03c7` replaces the voxel walker's long-double work-limit
precheck with an exact integer check, preserving traversal and rejection
behavior. The final native suite passed **1,281 tests**, zero failures and
four skipped. No repair budget, sensor rate or planning policy changed.

The final headline comparison alternated three preserved `d624002` baseline
runs with three `e8b03c7` runs, with detailed profiling disabled (255 cycles
per version). The supervisor was inactive throughout the audited 327-second
window; Docker events showed no probes or competing container starts. Every
run exited successfully with zero CPU throttling.

| Measure | Ring-index baseline | Integer-check candidate |
| --- | ---: | ---: |
| Median cycle | 183.88 ms | 177.16 ms |
| Mean cycle | 200.83 ms | 186.03 ms |
| p95 cycle | 330.08 ms | 288.24 ms |
| Maximum cycle | 340.37 ms | 298.01 ms |
| Mean input callbacks | 68.628 ms | 58.282 ms |
| Mean core planning | 132.193 ms | 127.735 ms |
| Complete cycles | 201 / 255 | 237 / 255 |
| Mean lattice vertices | 154.48 | 178.30 |

Candidate p95 values were 288.77, 288.11 and 288.01 ms, with 79 complete
cycles each. Mean time fell 7.37%, p95 fell 12.68%, and mean vertices rose
15.42%. Grid construction remains the largest stage at 107.332 ms mean,
followed by callbacks at 58.282 ms; Dijkstra averages 0.157 ms. The separate
detailed candidate profile measured insertion at 34.153 ms and ground repair
at 20.234 ms. Its nested clocks affect deadline outcomes, so it explains
costs rather than replacing the headline comparison.

This slice now meets the 300 ms timing threshold, but 18 cycles still lack
complete checks. It remains a historical 90-second, 2 Hz LiDAR-only diagnostic:
no depth, full exploration-run, controller or braking qualification is
established. Raw records, source/input hashes, native validation and complete
container-event evidence are under `_lanes/p1a-integer-guard-20261006/`, with
`integer-guard-comparison.json` as the final summary. Earlier profile, ring
and rejected-trial evidence remains separately preserved under the matching
`p1a-callback-profile`, `p1a-ring-index` and `p1a-callback-optimization` lane
artifact directories. Copies remain on Botman under
`/ssd/p1a-offline-bench-20261005/`. The supervisor remains inactive and no
benchmark or robot-stack containers are running.


### Persistent rolling-grid trial: path regression under diagnosis

Candidate `c3aa50e` searches the persistent GroundLayer directly with implicit
8-neighbor Dijkstra connections and one observed floor per column. Only the
robot root and exact target need transient connections. Existing spatial edge
certificates still check admissibility; global navigation is unchanged.

Native moving-obstacle validation exposed a map evidence problem: a current
obstacle hit could leave a voxel free after accumulated free-space evidence.
Fix `cfbddb0` makes a current hit occupied immediately while retaining miss
hysteresis. Both the control and candidate include this fix. The full native
suite passed 1,294 tests, zero failures and four skipped.

Three alternating control/candidate Orin pairs used identical input and
parameters, detailed profiling off (255 cycles per version). Supervisor state
and Docker events confirm no probes or competing container starts during the
141-second window; every run exited successfully with zero CPU throttling.

| Measure | Safe control `cfbddb0` | Rolling-grid trial `c3aa50e` |
| --- | ---: | ---: |
| Mean cycle | 183.60 ms | 131.58 ms |
| p95 cycle | 287.82 ms | 218.58 ms |
| Complete cycles | 217 / 255 | 220 / 255 |
| Published moving paths | 225 / 255 | 202 / 255 |
| Paths reaching target | 41 | 68 |
| Mean grid stage | 104.99 ms | 51.54 ms |
| Mean input callbacks | 60.62 ms | 60.49 ms |

The trial is faster but is **not accepted**: it loses published paths on
matched inputs. The comparison retains every cycle and 31 paired path
presence disagreements, including each path's geometry and refusal reason.
The replay `progress_m` field is controller feedback captured before planning,
not geometric progress of the newly published path; it must not be used to
classify those missing paths as stationary. Separate certificate traces
diagnosed root-connector sampling disagreement; their timing is not performance
evidence. The corrected comparison follows.

New `lattice_vertices` counts settled states and `lattice_edges` counts
admitted connections; neither is comparable to the old constructed-graph
counts. Safe raw runs, source hashes, native validation and full event audit
are in `_lanes/p1a-persistent-grid-20261006/safe-comparison/`, summarized by
`persistent-grid-comparison.json`. The earlier unsafe attempt remains under
`first-diagnostic/`. These historical 90-second, 2 Hz LiDAR-only replays do not
establish full exploration, depth, controller or braking qualification.


### Corrected rolling-grid comparison: availability regression remains open

Correction `d8b74cb` checks root-connector segments with the same sampling used
by the final certificate, avoiding repeated routes through a connector whose
whole-edge check passed but sampled segments failed. No safety check was
relaxed. The full native suite passed 1,294 tests, zero failures and four
skipped; the subsequently added connector regression also passed separately.

Three final alternating pairs compared safe control `cfbddb0` with `d8b74cb`
on the same inputs and settings, detailed profiling off (255 cycles each).

| Measure | Safe control | Corrected rolling grid |
| --- | ---: | ---: |
| Median cycle | 170.68 ms | 127.77 ms |
| Mean cycle | 183.34 ms | 141.41 ms |
| p95 cycle | 287.75 ms | 230.00 ms |
| Maximum cycle | 302.66 ms | 248.78 ms |
| Mean grid stage | 104.87 ms | 63.59 ms |
| Mean input callbacks | 60.53 ms | 61.25 ms |
| Mean core planning | 122.79 ms | 80.14 ms |
| Complete cycles | 216 / 255 | 222 / 255 |
| Published moving paths | 224 / 255 | 216 / 255 |
| Paths reaching target | 41 | 76 |

At this stage the performance improvement was measured, but the path-availability
regression remained open: the candidate was not accepted as behavior-equivalent
or robot qualified. Across the paired rows, 12 paths appear only in the control and
four only in the candidate. All three runs lose control paths at 78.9, 79.3
and 79.4 seconds and gain a path at 77.2 seconds. The repeated gap follows a
southward target change while the retained prefix points north; grid revisions
164–165 are temporarily disconnected, recovering at 79.7 seconds. The control
retains different root geometry and topology. Additional control-only paths
at 65.8, 81.3 and 89.4 seconds in run three reported incomplete checks. The
following ground-retry investigation diagnoses and addresses those intermittent
misses; the target-switch gap remains unresolved. At 81.3 seconds the first pair instead favors
the candidate. These are actual path losses, not merely stationary outputs.

Candidate per-run p95 was 226.76, 230.00 and 229.76 ms, with 74, 71 and 71
published paths. The supervisor remained inactive throughout the 144-second
event audit, with no probes or competing container starts. All six runs exited
successfully with zero throttling. Source hashes, raw rows, both native test
logs, all paired path geometry/reasons, and audit evidence are preserved in
`_lanes/p1a-persistent-grid-20261006/connector-final/`, summarized by
`connector-final-comparison.json`. Earlier uncorrected trials and temporary
traces remain separate. Full exploration, depth, controller and braking
qualification remains outstanding.


### SIMD scan traversal trial: rejected

The backend remains `RollingVoxelMap`; the package name `mgg_map_octomap`
is historical. A two-ray, double-precision NEON trial vectorized ordinary
crossing arithmetic while keeping voxel writes scalar. Boundary and tie cases
fell back to the existing closed-cell walker. No threads or GPU were used.

The Orin insertion microbenchmark compared the existing `d8b74cb` walker,
the same packet algorithm with explicit SIMD disabled, and explicit NEON.
Each scan contained 8,192 points; map-state, canonical MapChange and revision
digests matched in every workload. Reversed-order repeat means were:

| Workload | Existing walker | Scalar packets | NEON packets |
| --- | ---: | ---: | ---: |
| Ordinary rays | 15.717 ms | 13.059 ms | 14.680 ms |
| Long, range-clipped rays | 40.220 ms | 28.973 ms | 37.331 ms |
| Axis/tie-heavy rays | 8.669 ms | 9.592 ms | 10.478 ms |

Explicit NEON lost to scalar packets by 9–29% in both run orders, and the
packet algorithm regressed the tie-heavy workload against production.
Disassembly confirms additional explicit vector double minima/adds; the
scalar build also contains compiler-generated SIMD elsewhere. Thus packet
algorithm gains must not be attributed to explicit SIMD. The trial was
removed from production without a whole-planner replay or performance claim.

The native trial suite passed 1,302 tests with zero errors/failures and four
skips; all six ARM differential walker tests passed. The patch, new files,
source hashes, binaries, disassembly, test logs and measurements are preserved
under `_lanes/p1a-simd-20261006/`, summarized by `simd-comparison.json`.


### Bounded ground repair retry: intermittent misses recovered

Ground traces separated two causes. In the diagnostic retry experiment, ten
additional repair slices reduced pending ground to zero; eight immediately
recovered a path. The other two attempts remained blocked despite clean
ground, confirming that the target-switch gap is separate. Diagnostic traces
and their altered timing partitions are not headline performance evidence.

Production `975701f` makes at most one additional repair/replan attempt when
the first plan has no path, ground remains pending, and repair reduces that
pending work. Both attempts share the original absolute deadline and respect
cancellation; input rate and configured budgets are unchanged. Profiling
accumulates work across attempts. Native validation passed 1,298 tests with
zero errors/failures and four skipped, including deterministic interrupted
repair recovery and cancellation/deadline guards.

Three final alternating Orin pairs compared preserved `d8b74cb` against
`975701f`, with detailed profiling disabled and identical inputs (255 cycles each).

| Measure | Before retry | Bounded retry |
| --- | ---: | ---: |
| Median cycle | 128.01 ms | 159.73 ms |
| Mean cycle | 139.72 ms | 152.92 ms |
| p95 cycle | 229.96 ms | 234.98 ms |
| Maximum cycle | 248.47 ms | 280.08 ms |
| Mean grid stage | 62.98 ms | 72.94 ms |
| Mean ground stage | 10.16 ms | 10.84 ms |
| Mean input callbacks | 60.36 ms | 61.92 ms |
| Mean core planning | 79.34 ms | 90.99 ms |
| Complete cycles | 224 / 255 | 252 / 255 |
| Published moving paths | 218 / 255 | 240 / 255 |
| Paths reaching target | 77 | 90 |

The additional work recovers 22 matched paths with **zero control-only paths**.
Each candidate run has 80 paths, 84 complete cycles and 30 target-reaching
paths; p95 is 234.98, 234.80 and 234.86 ms. No intermittent incomplete-search
path losses remain in this slice. All runs still wait for a target at 64.0
seconds and correctly report fully checked no-progress at 78.9, 79.2, 79.3
and 79.4 seconds. The latter is the previously diagnosed transient
connectivity/retained-prefix gap, not pending-ground starvation; this change
does not claim to resolve it or establish equivalence with the older lattice.

The 142-second event audit found the supervisor inactive and no probes or
competing container starts. All six runs exited successfully with zero CPU
throttling. Exact source hashes, raw rows, phase validation, matched geometry,
native log and audit are under `_lanes/p1a-ground-retry-20261006/production-final/`,
summarized by `ground-repair-final-comparison.json`; temporary causal traces
remain separate. Full exploration, depth, controller and braking qualification
is still outstanding.

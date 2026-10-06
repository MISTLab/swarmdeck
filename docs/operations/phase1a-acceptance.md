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
between the recorded trial boundaries, and no recorded teleoperation. Both
start/stop exploration audit entries are required. Preserve the full native
command audit, including server-observed drive stream boundaries. Run duration
uses the harness boundaries, which include initial drone takeoff preparation.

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

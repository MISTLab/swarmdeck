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

# Check IDEaS simulation map geometry

Run from the repository root on the experimenter PC. Use the existing private
operator tunnel on `127.0.0.1:5273`. Keep evidence outside the checkout.
The following PowerShell examples assume an existing trial directory.

## 1. Sample the running mission

Set `$mission` to the expected simulator mission UUID for this run. It differs
from the trial UUID and the participant pairing code. Use a new output path.

```powershell
$trial = 'C:\path\to\trial'
$mission = '<simulator mission UUID>'
$samples = Join-Path $trial 'mapping.jsonl'
python scripts/ideas_map_sample.py $samples --mission $mission --seconds 900 --port 5273
```

This read-only GET samples `/api/fleet` once per second for 2–6 simulation
robots. The CLI accepts 1–86400 seconds. It never replaces an existing file.
A fleet or mission change, non-simulation adapter, or redirect stops collection.
Transient failures produce error records. Check the printed counts for missed
polls. The command exits nonzero on a fatal error or zero valid samples.

## 2. Compare with the completed trial

```powershell
$recording = Join-Path $trial 'recording.json'
python scripts/ideas_map_geometry.py $samples $recording --mission $mission --max-age-s 1 --max-offset-s 0.5
```

The checker verifies the recording checksum and simulator mission. Every
world event and mapping snapshot must contain the full recorded fleet.
Collection errors without snapshots remain in the rejection counts. During
a run, substitute `events.jsonl` for `recording.json` and keep `--mission`.
These provisional results infer fleet size from the first world event and
have `recording_bound=false`.

The examples cap telemetry age plus round-trip time at 1 s and the difference
between the local response timestamp and nearest world event UTC at 0.5 s.
These are analysis choices. No study acceptance threshold is implied. Each
world sample may be used once. Review rejected counts, matched times, gaps,
and simulation time span alongside the residuals.

The server sets `t_wall` when generating a fleet response. The checker uses it
to check response order and timestamp spread within that response. Multiple
responses can carry one producer measurement. The sample count therefore
counts matched responses and cannot establish distinct sensor captures.

For each pair within the shared component, the checker transforms the
navigation poses into that frame and compares their horizontal separation
with the simulated separation. It reports RMSE and nearest-rank p95 absolute
error in metres. This measures relative geometry only. A global shift or
rotation can leave all distances unchanged. Receipt times cannot establish
synchronized sensor capture.

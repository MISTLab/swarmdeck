# IDEaS simulation pretest

Use the SwarmDeck development environment with Python 3.12, the server's FastAPI, Uvicorn, HTTPX, WebSockets and PyYAML dependencies, and a built dashboard. The local gateway listens exclusively on IPv4 loopback. Keep the upstream simulation tunnel and the private experimenter URL on the supervisor's computer. Never forward either to a participant.

```powershell
npm.cmd --prefix ui ci
npm.cmd --prefix ui run build
.\.venv\Scripts\python.exe scripts\ideas_demo.py --benchbot --open
```

The managed profile requires the lab's SSH alias, the approved local tunnel to the isolated simulation on port 5273 and the separate lab service at `~/workspaces/mist-ideas-study-v6/MIST-study-runtime.py`. Its fixed actions are `launch` with a generated scenario on stdin, `stop`, and `observe` with a heartbeat on stdin and one complete fleet observation per line on stdout. The lab host provisions the image names and Compose isolation. No SSH key, admin URL, participant information or study recordings belong in this repository.

Without `--benchbot`, the gateway connects to an existing online simulated fleet. This mode supports UI testing only. It cannot verify the prepared world or operate package trials. The unfiltered SwarmDeck server and dashboards are privileged infrastructure. Access controls here apply only to the restricted endpoint, and require network separation from the backend.

## Interpreting interruptions

The gateway uses `GET /api/fleet?identity_only=true` to verify online
adapters and mission IDs. It keeps every fleet member in the check and
omits path and loop-closure histories. The default endpoint still returns
full telemetry. A compact response provides no map accuracy evidence.

A temporary loss of simulator verification pauses access to fleet resources
(HTTP 503, retry after one second). The gateway still checks identity and
freshness before forwarding a command. A different fleet, mission or
scenario returns 409. An expired or revoked participant session returns 403.
Runtime transitions appear as `simulator_access` in the trial journal.
If verification fails during the trial, scoring stays incomplete after
reconnection. Check the mission result separately from the delivery receipt.

For offline checks of relative geometry, see [mapping evidence](IDEAS-MAPPING.md).

## Run a trial

1. Select a pseudonym, duration, layout, team and targets. Use **Preview and place on map** for position changes. Optional grouped starts use the first clear indoor location. Choose **Medical packages and decoys** to set values, radius and any exit rectangle. Models are visual placeholders. Decoys have zero value.
2. Choose **Prepare scenario**. For a fresh run use **Launch / reset simulation**, even if a compatible scenario is already live. Wait for the verified fleet. Reset revokes the previous code. The simulation and its mapping run before the experiment clock.
3. Open the restricted dashboard at `http://127.0.0.1:5294/?ideas=1` on the paired endpoint. Copy the code into **Pairing code** and select **Connect to trial**. Use a single participant browser. Screen sharing is optional and requires a specific browser selection before starting. Share only the approved tab.
4. Select **Start clock**. The participant dashboard starts with a 2D raster. A dashed exterior uses the seeded start and the displayed raster transform, and disappears if the corresponding original map frame cannot be identified. No interior plan or package labels are sent by the station. Use **Layers** and **3D cloud** to switch views.
5. Stop exploration before ending the trial. **Stop recording** closes the participant interaction and finalizes the log. **Stop simulation** separately retires the dedicated sandbox. The wall clock and simulator clock can differ. A command acknowledgement alone does not establish arrival.
6. Check participant delivery, save the JSON and CSV, and save the optional WebM from the participant tab before pairing a new session. **Review a recording** verifies the event envelope and displays recorded world poses and encounter events. Video matching uses the session file name. Alignment to the capture event is approximate. An incomplete or missing delivery receipt needs review.

## Measurement limits

The station checks a full set of simulated robot IDs, a single mission identifier, a matching configuration digest and a fresh simulator stream. Package encounters use planar centre distance at a coherent simulator timestamp, with one gain per real package. No live camera classifier is used. World positions are journaled about once per wall-clock second for review. Exit cost applies only to timed trials with a configured rectangle and continuous verified observations. The implementation uses the latest full sample received at or before the wall-clock deadline, with a two-second transport guard. An early stop or interrupted stream leaves loss and net unverified. This engineering guard and the rectangle rule require protocol review.

Battery depletion and scheduled outages restrict goal submission. They do not simulate electrical failure or immobilize a robot. Camera accuracy, geometric map alignment, navigation performance, physical deployment, human-subject recording and measurement synchronization require independent validation.

## Review external clock alignment offline

Use the original station folder. The tool verifies the recording hash, sequence and required participant delivery receipt. It creates a new CSV, refuses overwrites and omits the participant code and marker text.

```powershell
python scripts/ideas_time_alignment.py recording.json timeline.csv
python scripts/ideas_time_alignment.py recording.json aligned.csv --anchors observed.csv
```

The optional `observed.csv` is a local interchange with the exact header `session_id,event_seq,device_ms`. Use at least two events independently observed in the same external measurement session. Valid station event kinds are start, marker, capture_start and stop. Both clocks must increase strictly. Match event sequence numbers against the original recording. Never use the station's own clock as evidence of an external observation. Device times may come from an authorized iMotions export after the laboratory confirms marker semantics and units. No vendor export schema or live iMotions/Ingescape connection is assumed.

Device estimates use piecewise linear interpolation in elapsed station time between measured pairs. Blank cells indicate missing observations or times outside that interval. Smart Eye estimates separately use the recorded start and end clock samples, when available, and the event's station UTC time. Preserve nanosecond fields as strings when importing into spreadsheets. Station timestamps have millisecond resolution, and the estimates have additional network and clock uncertainty. Neither estimate measures gaze or demonstrates synchronization accuracy.

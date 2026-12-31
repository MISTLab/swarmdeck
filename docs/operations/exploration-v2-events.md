# Exploration event stream (C4 / C4a)

Native telemetry is a stdout log line: `SDEVT1 ` followed by compact JSON.
ROS and Docker prefixes may precede it. The prefix plus JSON is at most
16,384 UTF-8 bytes (excluding the newline). Oversize and nonfinite events
are errors; nothing is truncated. Python and C++ producers use a stricter
15,360-byte transport budget, reserving 1,024 bytes for ROS/launch prefixes
and the newline before Docker's 16 KiB log splitting. Consumers still accept
16,384-byte events. No free-text planner log scraping is used.

```json
{"v":1,"kind":"goal","robot_id":"robot_0","stamp":null,"wall":1791028800.0,"boot":"123456781234423482341234567890ab","seq":0,"payload":{"goal_id":7,"phase":"started","reason":"accepted"}}
```

- `stamp`: simulated seconds, or `null` when unavailable. Offline consumers
  map `wall` (Unix seconds) using the recorder's wall-to-sim pairs. A missing
  mapping remains unknown, not zero.
- `boot`: UUID4 hex per process; `seq`: monotonically increasing from zero.
  Identity is `(robot_id, boot, seq)`, not a planner request/session ID.
- Python: `adapters.exploration_telemetry.emit_event(kind, robot_id, payload, stamp)`
  validates and writes a flushed line under a process lock.
  `parse_event_line(line)` returns `None` for unrelated lines and raises
  `ValueError` for malformed events; `validate_event(event)` preserves extras.
- Tests: `with capture_events() as events:` captures validated emissions from
  all threads without suppressing stdout. The module has no ROS dependency.
- C++: include `mgg_ros/exploration_event.h`; call
  `mgg_ros::explorationEventLine(kind, robot_id, payload, stamp_s)`, then
  `RCLCPP_INFO(logger, "%s", line.c_str())`. The helper validates the envelope,
  finite JSON and byte limit; Python consumers validate canonical payloads.

## p0 producers

| Kind | Payload / trigger |
|---|---|
| `goal` | `goal_id` (controller generation, integer), `phase`, `reason`. Accepted path → `started`; controller succeeded → `reached`; failed → `failed`; other finishes → `cancelled`, with the outcome as reason. |
| `done` | `{"declared":true,"state":"complete"}` on an accepted planner-complete status. |
| `safety` | `{"type":"tilt" or "collision","cause":"unknown"}` at tilt-retreat entry or an aerial collision rising edge. |
| `mesh` | Cumulative `MeshGate.counters()` nesting: `{source:{destination:{channel:stats}}}`. Once per simulated second per source, with `robot_id=source`. |

Adapter events use a null stamp rather than mistaking a hardware ROS clock
for simulation time. Collision events use the decoded ARGoS tick time, not
the bridge node's system clock; mesh events use snapshot sim time.
Goal events are not coupled to rate-limited timing text. A speculative route
that never flew does not terminate the active goal. Handover admission closes
its superseded legacy goal and starts the newly accepted generation.

Mesh counters contain `offered_bytes`, `delivered_bytes`, `offered_msgs`,
`delivered_msgs`, and `drops` (`disconnected`, `stale`, `budget`, `oversize`).
Per-source events split further by destination, then channel, only when needed
to fit the producer transport budget. Every fragment keeps the same nesting and stamp;
merge disjoint branches at that stamp. A single oversize unit raises, never
silently disappears. Counters are cumulative, not deltas. A new accepted epoch
allows a new emission even after simulation rewind; ignored snapshots do not.

## Canonical native payloads

Every row also requires **`session_id`** (execution session). `request_id` is
independent and per request. Producers may add optional fields.

| Kind | Required fields |
|---|---|
| `local_plan` | `request_id`, `duration_ms`, `outcome` (`path`, `no_path`, `waiting_for_map`, `blocked`), `path_length_m` (null without a path), `map_revision` |
| `local_exec` | `route_id`, `phase` (`started`, `reached`, `failed`, `cancelled`), `route_length_m` |
| `local_status`, `selector_status` | `status` (`moving`, `waiting_for_map`, `no_local_target`, `blocked`), `reason`, `map_revision`, `request_id`, `stamp` |
| `splice` | `route_id`, `outcome` (`accepted`, `rejected`, `broken`, `deadline_missed`), `deadline_missed` (boolean) |
| `selector_cycle` | `duration_ms`, `outcome` (`goal`, `no_goal`, `waiting_for_map`), `goal_id` (may be null without a goal), `map_revision` |
| `handover` | `goal_id`, `phase` (`started`, `reached`, `failed`, `cancelled`), `route_length_m` |
| `selector_request`, `local_request` | `request_id`, `continuation` (boolean), `pose` (nonempty JSON object/array), `stamp` |

Requests capture service-call inputs, including producer-defined mode,
objective or guidance data, not service names alone. Optional handover
acceptance fields do not constitute terminal success. Durations and lengths
are finite and nonnegative; identity fields accept strings or nonnegative
integers, and map revisions are nonnegative integers.

`local_plan` optional timing (MGG's local planner node): `phase_ms` splits
`duration_ms` by stage; `input_callbacks_ms` is the wall time the node's one
thread spent in its input callbacks (scans, odometry, feedback, guidance,
zones, peers, `set_mode`) since its previous cycle, the plans they ran left
out (MGG `fleet-inputcost` on). `duration_ms` + `input_callbacks_ms` is that
thread's work per planning period (0.5 s): above it, the node falls behind
its inputs. `tools/sim_trial.py` reports them as the `local_inputs` and
`local_period` planning stages.

`drone_goal` (MGG's planner, once a guidance tick of an exploring drone, no
`session_id`): `source` is `viewpoint` (its selector's goal), `passed_view`
(nothing open in its window: back along its own flown trail to the nearest
open viewpoint it passed), `shared_frontier` (nothing open in its window and
nothing remembered: to the nearest frontier the ground robots share, at its
flight height over it, the same way),
`roadmap` (without a coverage map: the legacy frontier route) or `none`;
`pose` is `[x, y, z]`. Optional: `goal`,
`gain`, `views` (`[open, validated]` in the window), `passed_views`,
`flown_nodes`, `selector` (`[status, reason]`).

## Saved runs

`Trial.save_logs` preserves container output including event prefixes.
Both it and `tools/sim_trial.py analyze RUN` extract `logs/*.log` into
`exploration_events.jsonl`, deduplicating identical identities. A conflicting
duplicate, schema failure, nonfinite value, oversize record, or corrupt middle
record fails extraction. An incomplete JSON/UTF-8 record on the final
event-bearing line of each file is counted and warned, even when Docker adds
a newline or ordinary shutdown logs follow; `exploration_events_stats.json` records
`event_count` and `warning_count`. Consumers must not treat incomplete evidence
as passing metrics. Corruption does not leave a previous extraction in place.
`save_logs` preserves commands, obstacle evidence, and the MGG log copy before
extracting events, so an extraction error does not discard that evidence.

Replay export, chronological merging (including wall-to-sim conversion), and
scoring belong to Tasks 6b and 7, not this module. Canonical exporter module:
`tools/replay_bundle.py`; there is no `tools.exploration_events` module.

# Exploration v2 Phase 2: global coverage and committed targets

Status: implementation in progress; P1 and P2 acceptance remain open.

Authority: `../specs/2026-10-03-exploration-architecture-design.md`, section 6 and section 10, and the existing cross-plan contracts. The user requests the simplest fast, usable exploration planner. Local motion remains the single-floor rolling grid and Dijkstra for ground robots, and the viewpoint selector plus EGO for drones. The map is not OctoMap.

## Implementation sequence

- [x] Integrate P1a and P1b source and deployment lanes without losing either test suite.
- [ ] Pass the integrated native and SwarmDeck gates; freeze an exact P1 image/source manifest before activating P2 behavior.
- [ ] Record three fresh 15-minute, five-robot SubT P1 trials with full-rate LiDAR, depth, calibration, requests and events. Retain these as the P2 area-per-robot-minute baseline.
- [ ] Qualify each robot on Orin using the required replay repetitions, input callbacks included. No dropped cycles, reduced scan rate, or substitute x86 timing.
- [ ] Implement a sparse 4 m coverage grid with deployment-frame coordinates, separate ground columns and aerial layers, revision fencing, explicit complete evidence, robot-type eligibility, cooldowns and claims. Pending work never means covered or unreachable. Corrections reopen affected cells.
- [ ] Feed the grid from authoritative global map/frontier evidence. Missing or incomplete coverage must withhold completion, including when a rolling local window has forgotten an area.
- [ ] Build the small navigation skeleton from actual own trail and certified routes: one or two portals per cell, adjacent-cell edges, keyframe anchors. Reuse graph shortest-path machinery. Keep home connectivity separate from exploration eligibility.
- [ ] Use one committed target selection path for persistent and short frontiers. Replan at most once per second except invalidation events. Require both minimum residence and improvement hysteresis for voluntary switches; covered, blocked or reassigned targets release immediately.
- [ ] Connect ground guidance and drone selector requests to owned exploring cells. Remove global exploration battery-distance filtering; the flight supervisor retains battery authority.
- [ ] Complete only after authoritative coverage has no eligible exploring or temporarily blocked work, with the required repeated drone no-target evidence. A local failure, timeout or pending map update cannot declare exhaustion.
- [ ] Emit coverage/target/completion evidence and extend the scorer so P2 revisit and area improvement use actual coverage rather than unavailable or proxy fields.
- [ ] Run all regression gates and three fresh P2 acceptance trials. Resolve failures and rerun affected gates. Remove superseded branches only after acceptance evidence supports removal.

## Focused verification

Core coverage tests cover negative coordinates, distinct ground robot types, pending observations, stale revisions, affected-only corrections, claim monotonicity and cooldowns. Tour tests cover alternating gains, minimum residence expiry, time reset and immediate release. ROS tests cover discovery-to-tour continuity, stale local status, unavailable inputs, correction invalidation, disconnected home and false completion. Integration tests must exercise the real producer and consumer interfaces.

## Acceptance ledger

Every run is evaluated separately, without averaging failures away. P1a: no-path at most 5%, long-route success at least 80%, at most two stops per 100 m, zero tilt and Orin p95 at most 300 ms. P1b: departure within 30 s, revisit proxy at most 15%, zero collisions and Orin selector maximum at most 100 ms. The existing P1 plans retain their controller and braking obligations.

P2: all section 6 behavior, zero false completion, drone revisit at most 10%, ground revisit at most 15%, and at least 50% more area per robot-minute than the frozen P1 baseline. Three 15-minute five-robot SubT trials without teleoperation are required. Store source/image identities, commands, raw records, scorer output and unresolved failures together. Diagnostic replay improvements alone do not constitute acceptance.

Hardware motion is not part of offline replay. Any missing controller/braking measurements require an explicit concrete test arrangement with the operator; simulation evidence must not be described as a hardware measurement.

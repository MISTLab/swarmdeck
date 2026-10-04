# C-SLAM performance patches

`upstream.repos` pins the sources. Apply the patches in
`deploy/docker/Dockerfile.cslam` order; do not apply them alphabetically.

- `cslam-unchanged-graph.patch` still collects peer graphs, but skips the solver
  when the collected measurement factors, initial poses, map epochs and origin
  exactly match a successful solve. Feedback-derived anchor/attitude priors are
  added only after comparing this immutable key. A remote-only change
  invalidates the cache. Failed solves are retried. Unchanged rounds publish the
  cached successful result with a new solution clock, preserving deferred adoption
  and restarted-consumer recovery. The bridge authority heartbeat is unchanged.
- `cslam-scancontext-index.patch` retains a ring-key KD-tree and searches up to
  63 newly appended keys directly. Every 64 additions rebuild the index. Ties
  fall back to the full tree to preserve upstream candidate ordering. Thresholds
  and the single-best-match API are unchanged.
- `cslam-scancontext-distance.patch` normalizes descriptor columns once and uses
  one matrix product for every sector pairing. Cyclic diagonals produce all yaw
  shifts, retaining zero-column exclusion and the original score definition.
- `cslam-upright-prior.patch` adds a `gtsam::Pose3AttitudeFactor` to every
  pose of the aggregate graph (sigma `backend.upright_prior_sigma_rad`, off at
  0). The factor is `Pose3AttitudeFactor(key, nZ = world up, sigma,
  bRef = R_odom^T * up)`: each pose keeps the gravity direction its odometry
  measured, so closures cannot tilt a chain and sloped poses keep their slope.
  The earlier version forced poses within `upright_prior_level_max_rad` (0.05
  rad) of level to exactly level. After `cslam-gnc-known-inliers` made attitude
  priors un-rejectable, that tilted a component frame 2.3 degrees in live run
  1. The gate existed only to spare ramps from the level prior, so it went
  with it: the parameter is no longer declared or read. On hardware the
  measured attitude is Fast-LIVO2's IMU gravity estimate; see
  `docs/operations/known-issues.md` for the trade-off. The native
  `pose_graph_inliers` test checks a chain on a 2.5-degree slope with a
  10-degree bump, which keeps its odometry attitude within 0.1 degrees.
  Inter-robot closures carrying 1.8 degrees of roll and pitch error and a
  tilted alias cluster leave both chains within 0.1 degrees away from the
  closure endpoints.
- `cslam-downsample-buffer.patch` converts ROS float32 points to contiguous
  float64 arrays in NumPy before Open3D downsampling. Voxel centroids and
  nonfinite-point rejection are unchanged.
- `cslam-optimizer-election.patch` (applied last) changes who optimizes.
  Upstream `is_optimizer()` deferred to any current neighbour with a lower
  origin id, and the optimizer only solved robots joined to it by inter-robot
  closures. A robot in range of robot 0 but not linked to it was never
  optimized, so its intra-robot loop closures never corrected its drift
  (diag-home Q2: 3.8 m on robot_1, 2.3 m on robot_2).
  - A robot now defers only to a neighbour with priority (lower origin, then
    lower id) in its *linked set*: the current neighbours joined to it through
    accepted inter-robot closures, directly or transitively
    (`linked_robots()`). An unlinked robot optimizes its own graph.
  - The optimizer requests pose graphs only from its linked neighbours. The
    request still names every current neighbour, so each reply reports all of
    that robot's links. A robot with no linked neighbour requests nothing.
  - A link joins the solved set only if both robots' graphs report it. So a
    robot that has not received the closure yet, and still optimizes alone,
    is not also solved by another robot.
  - `still_optimizer()` repeats the election when the graphs are in (before a
    solve or a cached unchanged-graph result) and before a result is shared.
    A closure that arrived since the election, in this robot's view or in a
    collected neighbour's report, can link it to a robot with priority. The
    round is then skipped or its result dropped, with an INFO log (`Skipping
    pose graph optimization` or `Dropping pose graph solution`).
  - A robot with priority includes a robot only after asking for its graph,
    so the request is the evidence of ownership. A robot asked by a robot with
    priority, whose reply names a link, is claimed (`yield_to()`): its current
    round is revoked, and its solve is discarded unpublished even if the claim
    lapses before the solve ends. It then does not optimize for two start
    periods, renewed by each request or result from that robot, until its own
    view of the closures catches up. An applied solution from a robot with
    priority claims it the same way. A reply naming no link cannot join the
    requester's set, so it does not claim the robot.
  - Replies are correlated with the request. `RobotIds.request_id` names
    the requester's collection round (random start, incremented each round).
    `PoseGraph.requester_robot_id` and `PoseGraph.request_id` echo it, and
    only a reply to this round's request is collected. Without that, an
    older graph on the shared `/cslam/pose_graph` topic (a delayed reply to
    an earlier round or to another robot) could complete a collection with
    a clock from before the robot's revocation. Both owners would then
    publish at the same clock (review r1). This changes the two messages
    (new fields, defaults 0), so every peer must run the same image.
  - One interleaving remains: the robot shares its result after the request
    was sent but before it handles it. That result precedes the reply, and
    the reply to this request carries its solution clock, so the owner's
    result has a strictly higher clock. The peers (`applied_solution_clock_`) and the bridge
    (`autonomy/cslam.py`, `solver_rank`) then adopt the owner's result. At most
    one result escapes per handover, because a robot shares at most one result
    per round.
  - Ordering rule, shared by every consumer: a larger solution clock is
    newer; at an equal clock the result with the election's priority is
    newer (lowest origin id, then lowest optimizer id). It is defined once in
    `autonomy/solution_rank.py` and used by the bridge (`autonomy/cslam.py`)
    and the adapters' authority readers (`MappingAuthority`, peer
    coordination, via `accepts_authority_update`). The peer applies the
    same rule in `optimized_estimates_callback` (`applied_origin_id_`).
    Upstream preferred the higher optimizer id, which is the old owner at a
    handover. Equal clocks still arise under correlation when the new owner
    never asks the old owner, because it lacks the older closure that links
    them. The same-clock results of the old and the new owner then resolve
    to the new owner, in either delivery order, everywhere.
  - Authorities carry `solution_origin` (the origin robot index) next to
    `solution_order`, which stays `[clock, optimizer]`. A producer without
    the field ranks with origin = optimizer.
  - Solution clocks, map epochs, the anchor prior and the attitude prior are
    unchanged. When a link appears, the new owner's first solution orders
    after the previous owner's, and the bridge adopts it as a merge (new
    anchor).
  - The native `pose_graph_election` test runs three real `DecentralizedPGO`
    instances that exchange requests, graphs and results over ROS. It checks
    that unlinked robots optimize alone, with robot 1's intra-robot closures
    cutting a 2.5 m drift to 0.25 m. It checks the 1-2 pair beside an
    unlinked robot 0, the 0-2-1 chain, a link appearing between rounds and
    during a solve, a robot that has not yet received the closure, and a link
    reported by only one side. It also checks the review r0 race: a closure
    that reaches robots 0 and 2 but not robot 1 while robot 1 solves {1,2},
    where robot 1 must publish nothing. It checks that an escaped result
    orders before the owner's. It covers review r1: a stale reply from robot
    1 arrives before robot 0's request is handled, and robot 0 must still
    wait and order strictly after the escaped result, with robots 1 and 2
    ending on robot 0's solution in either delivery order. It covers review
    r2: robot 0 lacks the older 1-2 closure and never asks robot 1, both
    owners publish at the same clock, and robot 2 must end on robot 0's
    result in either delivery order, then on robot 0's {0,1,2} at a larger
    clock once the closure arrives. Finally, it
    checks the equal-clock tie-break in both orders. The native build needs
    the patched `cslam_common_interfaces`, which the image provides.

The bridge normalizes directly in the cloud callback and flushes captures on
keyframe and raw-provenance events. Each DDS-delivered cloud is now considered:
the previous 50 ms latest-cloud coalescing is gone. At the configured 10 Hz lidar
rate this does not increase normal work, but under executor overload up to the
sensor QoS queue depth (5) of queued clouds can be considered. A newer cloud still
replaces an older cloud waiting for capture-time TF. There are no idle 20 Hz normalization or
10 Hz capture-join polls. Missing capture-time TF arms an on-demand steady-clock
retry, backing off from 50 ms to 1 s. A pending cloud is discarded after the
existing 3 s sensor-freshness limit, with a rate-limited warning; a newer cloud
replaces it. A raw/provenance join retains its existing 0.5 s grace period with
an on-demand deadline timer. Both steady-clock retry timers are allocated once,
then rearmed with `reset()` and canceled when no work remains. Only the snapshot
timer remains active at idle. `status.json.capture_tf_lookup_misses` counts failed
capture-time TF lookup attempts (including retries), so the controller can measure
the miss rate. The 1 Hz snapshot cadence, write-on-change status behavior,
authority thread and epoch fence are unchanged.

At 10 Hz lidar, removing 30 polling callbacks/s moves about 10 useful normalization
callbacks/s into the cloud callback; the net saving is about 20 idle callbacks/s,
not 30. Parked clouds are still checked at 10 Hz. This scheduling reduction alone
is not evidence of a material CPU reduction or of meeting the parked <10% target;
measure it alongside TF misses and the upstream solver/scoring savings.

RGB-D caches remain bounded (8 records, 64 MiB per stream, 16 MiB per message)
and decode-free. Frames up to 250 ms before a scan can be valid color sources;
opening a cache only after forwarding that scan would lose those observations.

## Focused verification

Build from the repository root:

```sh
docker build -f deploy/docker/Dockerfile.cslam -t swarmdeck-cslam:lane .
```

Run native tests and Python tests against the actual patched upstream modules:

```sh
docker run --rm -v "$PWD/deploy/cslam/tests:/tests:ro" \
  -e PYTHONPATH=/cslam_ws/src/cslam -e PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  swarmdeck-cslam:lane bash -lc '
    . /opt/ros/jazzy/setup.sh
    . /cslam_ws/install/setup.sh
    bash /tests/run_pose_graph_test.sh
    cmake -S /tests/native -B /tmp/native-tests
    cmake --build /tmp/native-tests -j2
    /tmp/native-tests/pose_graph_inliers
    /tmp/native-tests/pose_graph_election
    /tmp/native-tests/pose_graph_rounds
    /tmp/native-tests/pose_graph_rounds residual
    python3 -m pytest -q -p no:cacheprovider /tests/test_*.py
    python3 /tests/benchmark_scancontext.py
    python3 /tests/benchmark_downsample.py
    python3 /tests/benchmark_scancontext_distance.py
  '
```

The Python repository suite does not collect these upstream-dependent tests;
run them in the image. Bridge tests remain ROS-free under
`autonomy/tests/test_cslam_bridge_solutions.py`.

## Run-8 closure quota and drift diagnostics

`cslam-closure-quota.patch` supersedes the lifetime pair cap after the epoch
patches. Defaults in `cslam_lidar.yaml`: 2 accepted/in-flight registrations per
unordered pair per rolling 300 s; 30 m spatial novelty in each **known** robot's
own odometry frame, against every earlier accepted closure and in-flight request.
Keyframe odometry is already on the local pipeline; no wire messages change.
Unlike trajectory distance, spatial novelty prevents spending the quota by
circling back to the same hangar. A broker normally knows only its own side;
for unrelated pairs it can enforce rate but not spatial novelty. The quota is
per broker, not consensus: partitioned brokers may race. Failures release slots,
lost requests expire after 300 s, duplicate successes count once, and robot map
epoch changes clear that robot's history. Temporarily blocked candidates remain
eligible for selection later. The 18-inlier/0.40-overlap gates are unchanged.

Run 8's measured late R3 displacement was about 2.5 m lateral and 0.9 m vertical
across 150 m: `hypot(2.5, 0.9)/150 = 0.0177 m/m`. This does **not** justify
raising the simulation's 0.02 m/m term: the actual translation gate multiplies
sigma by 5, already allowing 15 m over 150 m. The old 105 rejection logs omitted
candidate IDs and all residuals, so they cannot distinguish rotation aliases,
short-baseline translation errors, missing odometry, or accumulated drift.
Run-13 capture-odometry replay supersedes that allowance: simulation now uses
`5 × max(0.2 m, 0.002 m/m × path, reported covariance sigma)`, capped at **1 m**.
The cap is decisive on long revisits; lowering only the old 0.25 m floor would
leave most wrong slides admitted by the path term. Across six trials this keeps
525/525 closures with ground-truth translation error <0.3 m, refuses 34/34 with
error >1 m, and keeps 7/8 in between. The largest good odometry residual is
0.237 m; the smallest bad is 1.109 m. Hardware retains its uncapped envelope.

With these settings the simulation intra floor and slope are inert under the
1 m cap: `5 × 0.2 m` already equals the cap, so the effective bound is constant.
Raising the cap re-enables the `0.01 m/m` path allowance above 100 m and can
re-admit slides; it is not an isolated increase in long-loop recall. At the
observed roughly 0.002–0.0022 m/m drift, true revisits may reach the cap after
about **450–500 m** of odometry path between their keyframes. This is an estimate,
not a fixed path cutoff. Earlier optimized closures do not reset the raw-odometry
residual used by this gate. In longer trials, watch intra translation rejections
with `path_m > 300 m`, verify the registrations against ground truth, and track
good-revisit recall before changing the cap or path allowance.

Rejections log IDs,
failed gates, translation/vertical residuals, rotation residual, both bounds,
path length and path/covariance sigma terms at INFO (at most once per 5 s).
Vertical residual is in the first keyframe's body frame and is part of the 3-D
translation gate, not an independent vertical limit. Re-tune only from those
terms plus verified registration ground truth, not the aggregate rejection count.

`cslam/closure_rejections` is a robot-local transient-local JSON counter snapshot
(depth 1), published on change at most every 5 seconds. Registration failures and
odometry `translation`, `rotation`, `invalid_pose`, and `missing_odometry` gates
are counted without log throttling. The bridge exposes valid local mission/epoch
snapshots as `status.json:closure_rejection_counters` (null before receipt).
Counters reset with the lidar's epoch; this does not change admission thresholds.

For upstream API compatibility, run `tests/check_closure_quota_api.py` inside the
built C-SLAM image after sourcing its installed workspace. It uses the real
`AlgebraicConnectivityMaximization` selector and the installed admission block,
including quota overflow, restoration of consumed candidates, and renewal. Its
edge keys are flattened 4-tuples; `ClosureQuota.key` is intentionally a different,
private pair-of-pairs key. The test also checks odometry/capture ID correspondence
and the `cslam/keyframe_odom` subscription against the installed lidar producer.

`tests/smoke_lidar_rejection_counters.py` imports the real patched lidar handler,
initializes it on a ROS node, and waits for its real 5-second rejection-counter
timer to publish to a local DDS subscriber. Run only in an isolated
`docker run --rm --network none` container with private IPC, after sourcing the
installed workspace (e.g. `ROS_DOMAIN_ID=221 RMW_IMPLEMENTATION=rmw_fastrtps_cpp`).
It needs no sensors, simulator or external peer and checks payload fencing and
transient-local QoS. This is startup/telemetry validation, not registration quality.

## Optimizer inter-robot consistency and evidence

The final two patches are applied after the quota/counter patches:
`cslam-closure-instrumentation` and `cslam-inter-robot-gate`. Rebuild **every** C-SLAM image together: result diagnostics
and immutable registration stamps extend the wire contract. No joint poses are
added to OptimizationResult and no peer keyframe-odometry subscription is added.

Accepted registrations log fitness, TEASER inliers and the published SE(3)
measurement. Quota reservations log the broker and endpoint IDs. Every solution
carries closure measurements and GNC weights, trusted-pre-solve weights, each
gate decision/residual/bound/path, and pre-solve milliseconds. The bridge keeps
these even for solutions its adoption guard refuses, beside `graph_solution.json`
in `solution_diagnostics/<run_id>/<clock>_<optimizer>_<publisher_epoch>.json`. Cached reports retain
the diagnostics of their cached solve, not an intervening discarded solve.

At the optimizer, each changed graph is canonically ordered by registration stamp
and endpoint IDs (reverse duplicates count once). Odometry and intra closures,
plus the earliest links needed to join disconnected components, form the trusted
pre-solve graph. GNC protects odometry and priors in **both** solves. A deterministic
odometry-first measurement spanning tree and canonical gravity-aligned anchor
(smallest graph key, zero translation/yaw) seed the joint pre-solve. The original
elected-optimizer pose prior is retained only for the final solve. Attitude
factors still come from collected optimized values, so their gravity inputs can
change between rounds even when closures do not. Each other inter
closure is checked against that reference and its shortest trusted-graph path.
Refused closures of the same pair get PCM re-admission only with another distinct
closure agreeing within 1 m/3 degrees in the first closure's relative frame, with at least
30 m separation on each robot and no shared keyframe.
Admission is recomputed on every changed graph, including across elections.
First links cannot be checked for consistency; this remains a deliberate limit.

`backend.use_simulation_model` is set only for the simulation capture provider,
not merely for ROS simulated time. The YAML has separate hardware and simulation
gate envelopes. Simulation uses translation max(0.3 m, 0.005 m/m × path) × 3 and
rotation max(2 degrees, 0.01 degrees/m × path) × 3 (a **6-degree** minimum bound).
The rotation slope rejects run-14 on-3's `(1,174)->(2,136)` alias: its 7.39-degree
residual at 126 m passed the old 7.56-degree bound but exceeds the new 6-degree
bound. The largest good run-14 rotation residual was 0.6 degrees. Persisted
run-14 replay catches that one bad admit, loses none of the 72 good admits and
retains all 77 refusals (first links excluded). This is in-sample evidence, not
a new live-trial qualification.
Run-13 persisted-residual replay retains all 71 good admits and 63 refusals and
catches all four wrong admits. The 0.3 m floor adds headroom against the observed
1.1–1.2 m slide cluster rather than fitting the least-tight passing envelope;
the closest observed translation rejection margin is 0.311 m.
Simulation additionally caps errors at 5 m / 10 degrees. Hardware keeps the
conservative intra-gate envelope, 0.5-radian rotation cap and a lenient 100 m
translation cap.
A failed pre-solve publishes no fallback result. Pre-solve reuse is deliberately
not implemented: native growing-graph feedback changed the support attitude
factors in 9/9 transitions, defeating an exact cache. Removing wrong intra
closures addresses the observed cost spikes without a second gravity model.

Native tests also include `closure_diagnostics`, `inter_robot_gate`,
`pose_graph_gate` (real optimizer and stamp serialization), and
`benchmark_inter_robot_gate`. The run-12 fixture uses the diagnosed 2.6 m slide
and 17.3-degree rotation error; it is an inferred measurement, not a recorded raw
registration. The benchmark is a synthetic 2000-keyframe graph, not a live replay.

`cslam-backend-noise.patch` follows the gate. `backend.noise.hardware` preserves
0.1 m/0.01 rad for odometry and closures; `backend.noise.simulation` uses odometry
sigma = floor + drift × measured 3-D keyframe step (2 mm/0.02-degree floors,
0.02 m/m and 0.2 degrees/m), and 0.4 m/2.5-degree closure sigmas. At a 0.25 m step
that is 0.007 m/0.07 degrees. Stationary keyframes keep positive floors. Both
intra and inter closures use closure noise; anchor/attitude priors are unchanged.
Peer graph messages already carry factor sigmas, so both solves use the same
model regardless of optimizer. Native `backend_noise` checks the formulas and
`pose_graph_noise` exercises actual callbacks and serialized noise values.

### Review-round safeguards and simulation spacing

PCM confirmation now requires distinct keyframes and at least
`pcm_min_separation_m` (30 m by default) on **both** robots in the reference.
Simulation envelopes have absolute caps of 5 m / 10 degrees. Hardware caps are
intentionally lenient, 100 m / 0.5 rad, only to stop unbounded growth until real
odometry drift is qualified; tightening hardware is a separate decision.

Diagnostics round translations/paths to 0.0001 m and angular residuals/bounds to
0.001 degrees (encoded as radians); quaternion components and weights use six
places. Non-finite values serialize as null. The bridge skips a new diagnostics
file if payload and mission/producer/epoch identity match its last successful
write. `status.json.backend_status_counters` exposes epoch-fenced
`pre_solve_failures` and `missing_keyframe0_skips`, supplied by the backend's
transient-local heartbeat telemetry even when there is no solution. Both causes
emit WARNs. Missing keyframe 0 returns to IDLE for the next round rather than
spinning every optimization-loop tick. Initial keyframe readiness now requires
three odometry readers (bridge, quota, backend) and two point-cloud readers
(bridge, descriptor detector); neither topic's threshold blocks the other.

Simulation alone defaults to 0.5 m distance keyframes and a ten-keyframe intra
exclusion window. Hardware remains 0.25 m / 20. For a simulation A/B trial set
`SWARMDECK_CSLAM_KEYFRAME_SPACING_M=0.25` (passed to all compose peers); the intra
window is `ceil(5 m / spacing)`, at least one frame. Only a simulation capture
provider selects this override: simulated ROS time on hardware does not.

Spacing dependencies checked:
- Distance-triggered scene-counter resets now require 0.5 m in simulation.
  Scene-change fraction/range, the five-second period and twelve-frame stationary
  cap are unchanged. Scene keyframes mean the count-based intra exclusion is
  only an approximate five-metre window, not a traveled-distance gate.
- `CslamMapper.capture` creates one capture per unique keyframe, with no fixed
  spacing assumption. Bridge joins, raw provenance and IDs remain one-to-one.
  Fewer captures mean less descriptor/registration and map-product work, but also
  fewer observations; map coverage needs the planned A/B measurement.
- Backend odometry noise uses the actual 3-D step: at 0.5 m the simulation sigma
  is 0.012 m / 0.12 degrees. The 0.25 m formula tests and run-12 fixtures remain as
  historical/regression cases, not assertions of the deployed default. The
  realistic-drift outcome test now runs both 0.25 m and 0.5 m steps.
- The bridge's 0.25-second snapshot/authority cadences and the mapper's 0.25 m
  large-correction threshold are unrelated and unchanged. Quota/PCM separation
  is in metres and does not scale with keyframe IDs.

Use `ctest --test-dir /tmp/native-tests --output-on-failure` after the native
build to include hardware and simulation inliers/rounds/residual cases plus the
realistic-drift fixture. Its correct closure retains final GNC weight 1 at both
spacings, but a 4–5 degree residual remains: this tests retention, not perfect
correction of the two chains' opposite yaw drift. The turn-in-place rotation
floor, late-earlier-stamp first-link replacement and mixed-image detection remain
qualification/procedural notes, not fixes in this round.

## Directional mesh topics for peer traffic (exploration v2)

`cslam-mesh-endpoints.patch` is applied last. It routes every robot-to-robot
C-SLAM endpoint through `cslam/mesh_topics.h` (C++) or `cslam/mesh_topics.py`
(Python), which the image copies from `deploy/cslam/include/cslam/` and
`deploy/cslam/`. `swarmdeck_peer/cslam_bridge.py` observes its peer streams
through the same Python helper.

- **Switch.** `peer.launch.py` sets the ROS parameter `swarmdeck.mesh_topics` on
  the three C-SLAM nodes and the bridge. It is true only when the C3 resolver
  returns `v2` for `SWARMDECK_EXPLORATION_ARCHITECTURE`; unset means `legacy`.
  Under `v2` the peer names must be `robot_<index>`, because the relay
  addresses C-SLAM index N as `robot_N`. Exploration v2 Task 4c sets the
  environment variable from the scenario.
- **Disabled (default, and every hardware deployment).** The helpers return the
  legacy topic and QoS unchanged, and each peer subscription stays a single
  subscription. `tests/mesh_legacy_graph.json` is the ROS graph of an unpatched
  peer. The live check compares the disabled graph with it, topic for topic
  and QoS for QoS.
- **Enabled.** A peer publishes on `/swarmdeck/mesh/tx/robot_<local>/<channel>`.
  It hears each source robot on
  `/swarmdeck/mesh/rx/robot_<local>/robot_<source>/<channel>`, with one
  subscription per source. Every robot is a source, including itself, because
  the relay returns a robot's own messages.
  - `<channel>` is the legacy topic resolved in the `/r<local>` namespace, with
    the leading `/` dropped and every `/` replaced by `_`. For example,
    `/cslam/inter_robot_loop_closure` becomes `cslam_inter_robot_loop_closure`,
    and `cslam/get_pose_graph` on robot 1 becomes `r1_cslam_get_pose_graph`.
  - Mesh endpoints are volatile, including the formerly transient-local
    inter-robot closures (`mesh_qos`). A late subscriber therefore never
    receives history that the mesh did not deliver.
  - Nothing reaches a peer unless the mesh relay (`swarmdeck_mesh_relay.py`,
    Task 4c) copies it from the tx topic to the rx topic.
- **Manifest.** `mesh_endpoints.json` lists every C-SLAM publisher and
  subscription with its message type, logical topic, channel, owners, legacy
  QoS and scope.
  - **Peer** endpoints are the ones the relay routes:
    - heartbeats, which also feed the epoch fence;
    - global and local descriptors (point cloud and image), with their
      requests and the broker's matches;
    - inter-robot loop closures;
    - pose-graph requests and pose graphs;
    - optimization results.
  - **Owners** tell the relay where a message goes: `subscriber_owners:
    ["robot_N"]` delivers to the robot that `{N}` names, and `["any"]`
    broadcasts.
  - **Neighbour management** (`get_current_neighbors`/`current_neighbors`) is
    local. Election and rendezvous ride on the heartbeats and pose-graph
    requests. The simulated rendezvous schedule opens no endpoint.
  - **Operator scope** covers the visualization topics, which are never gated.
  - The global-descriptor and match topics come from the
    `frontend.*_topic` parameters. The manifest records their values in the
    shipped `cslam_lidar.yaml`.
- **Audit.** `tests/check_mesh_endpoints.py --source /cslam_ws/src/cslam
  --manifest /tmp/mesh_endpoints.json` runs in the image build. It fails, with
  `file:line`, on any of these:
  - an unlisted endpoint;
  - a peer endpoint that does not call the mesh helper inline;
  - a transient-local peer endpoint without `mesh_qos`;
  - a local endpoint that uses the helper;
  - a legacy QoS that differs from the manifest;
  - a manifest entry that no endpoint matches.

  The audit covers `create_publisher`/`create_subscription` only. The
  `message_filters` sensor subscriptions are robot-local inputs.
- **Live check.** `tests/check_mesh_endpoints.py --graph --robots 2 --robot 0
  --mesh-topics true|false` starts one peer's three C-SLAM nodes and prints the
  graph they open. `tests/deployment/test_cslam_mesh_endpoints.py` runs it with
  `--network none`, and also checks the helpers in the image against
  `tests/mesh_topic_cases.json`.

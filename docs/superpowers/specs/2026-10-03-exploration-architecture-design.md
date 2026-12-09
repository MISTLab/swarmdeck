# Exploration architecture v2: a refurbished MGG with receding-horizon local planning, coverage-based global planning and opportunistic fleet sharing

**Status:** design, approved section by section in conversation on 2026-10-03; awaiting written-spec review.
**Scope:** SwarmDeck plus MGG (and the ARGoS simulation plugins they need), for ground robots and the drone, in simulation first, then on hardware.
**Evidence base:** `/tmp/swarmdeck-lanes/explore-arch/` (`architecture.md`, `comparison.md`, `review.md`, `summary.md`); the il3 SubT session logs in `/tmp/swarmdeck-lanes/explore-arch/evidence/il3/`.

## 1. Purpose and success

Exploration must work for deployment, not just in the simulator.

On the current stack (MGG `9494a98c4e47bd341bb9859ab2d604c415aba1b8`, SwarmDeck `53e943af9579f904d2ddfb57f803fc666fce2dec`), the SubT simulation shows the following.

**Ground robots:**
- 39 % of plan requests return no path.
- Paths are only 2.5–3.5 m long, and longer routes fail before their end.
- Robots follow each other.
- "Exploration complete" is declared with 175 frontiers left.

**Drone:**
- It barely leaves the first room.
- It spends 32 % of its time in cells it has already visited, and keeps going back and forth at the first intersection.
- Its tour was disabled in 332 of 442 plans, because the battery reach cap rejects every target once home is unlinked.
- Its plans would take 0.85–2.3 s on a Jetson Orin.

**Map:** the fused map never recovered from one false loop closure.

The architecture below follows the working principles of proven SubT and exploration planners (GBPlanner2, TARE, M-TARE, FUEL, RACER):
- separate the local planner from the global one;
- execute with a receding horizon;
- keep frontier and coverage structures incrementally up to date;
- commit to a tour;
- base "done" on coverage;
- partition space between robots, and share coverage opportunistically at low bandwidth.

It reimplements those ideas inside MGG and SwarmDeck. **No third-party planner code is adopted or copied.** For the record, FUEL is GPL-3.0; RACER has no licence; TARE, FAR and M-TARE carry only a "BSD" package tag without licence text; and M-TARE is ROS 1 only.

Success is measured by the automatic run scorer (§9) on 15-minute runs of the 5-robot SubT scenario with no teleop. The phase targets are in §10.

## 2. Binding decisions

1. **MGG stays.** It is refurbished, not replaced by TARE, FAR or another explorer.
2. **Local and global planning are separate components.** The local planner works with a receding horizon.
3. **MGG's local map is a rolling, non-accumulating map,** like EGO's, built from the robot's own scans in its own odometry frame.
4. **The drone's local planner is EGO.** On the drone side, MGG becomes a viewpoint selector on its own small rolling voxel map.
5. **Ground robots use the Nav2 controller only**, MPPI or Regulated Pure Pursuit (RPP), with a local costmap that mirrors MGG's terrain verdict. There is no Nav2 planner server, behaviour tree or recovery behaviours. This choice keeps support for many robot types: differential drive, skid steer, omnidirectional, Ackermann, legged and humanoid, through `cmd_vel`.
6. **Ground robots may reverse**, but only when they can't turn on the spot, and only for a bounded distance along their own track.
7. **Drone ownership:** the drone owns aerial cells (elevated spaces, pits, shafts). When none are left, it scouts ahead of the ground robots.
8. **Robots share their skeleton, claims, targets and coverage, but not full roadmaps.**
9. **Communication** is a 50 m multi-hop mesh (802.11s + batman-adv), simulated as an ARGoS medium.
   - The base station sits near the deployment area by default and is configurable.
   - Unlimited range is a simulation option.
   - Only robot-to-robot traffic is gated first; operator traffic is gated later.
   - Link rate ranges from 300 Mbps close up to 2 Mbps at the range limit.
10. **A robot disconnected from the base explores for a configurable timeout** (default 10 minutes, per robot type), then returns home. If it meets another robot on the way, it hands over its data, which is then forwarded to the operator, and resumes exploring. A disconnected robot that is met takes custody of the data.
11. **Home:**
    - The route home is the robot's own trail, so it can't be lost.
    - A home-routing problem raises an alert and the robot keeps exploring.
    - When out of comms, the robot follows the disconnection rule (§7.4).
    - Battery always takes priority.
12. **Blocked cells** are first offered to other eligible robot types. Only when every eligible robot has failed do they become `unreachable`; unreachable cells then count as done, and are listed for the operator.
13. **Swarm-SLAM stays the multi-robot back end,** with opportunistic rendezvous and GNC outlier rejection. Its configuration is verified, not replaced.
14. **Unchanged:**
    - MGG is the planner for every goal, because of slopes.
    - Drone exploration is full 3D.
    - Plans take about 1 s or less on a Jetson Orin.
    - The certified ground terrain rule (one sliding-window step-and-grade rule at native spacing) and the body checks are reused.
    - Robots are ordinary obstacles; there are no peer discs.
    - No stopgap fixes to the current stack.

## 3. Components and data flow

```
GROUND ROBOT                                         DRONE
own scans ─► MGG LocalMap (rolling, 2.5D+voxels)     own scans ─► MGG rolling voxel map
              │                    │                               │
              ▼                    ▼ traversability layer          ▼
   MGG LocalPlanner (receding,     Nav2 local costmap     MGG ViewpointSelector
   0.5–1 s, certified terrain,      (mirrors MGG verdict)  (frontier clusters in window,
   turn room, short reverse)               │               next goal before arrival)
              │ spliced LocalPath          ▼                       │ goals
              └──────────────► Nav2 controller_server        EGO (rolling map, path,
                               (MPPI or RPP) ─► cmd_vel      trajectory, escape)
              ▲                                                    ▲
              └───────── MGG GlobalPlanner (≤1 Hz, event-driven) ──┘
                         coverage grid · skeleton · own trail home · tour · done
                         (on the robot's global map, §8)
                                   ▲
                         CoverageLink (SwarmDeck adapter; via the mesh)
```

| Component | Repo | Rate | Inputs | Outputs |
|---|---|---|---|---|
| LocalMap (ground) | MGG | per scan | own cloud, odometry | voxels; 2.5D ground layer; dirty regions |
| LocalPlanner (ground) | MGG | 0.5–1 s, plus on invalidation | LocalMap, guidance, odometry | LocalPath (prefix + extension); status |
| Traversability costmap layer | MGG publisher, Nav2 consumer | per LocalMap update | LocalMap terrain verdicts | costmap obstacle layer |
| Nav2 controller | Nav2 | controller rate | spliced path, costmap | `cmd_vel` |
| Rolling voxel map (drone) | MGG | per scan | own cloud, odometry | voxels; dirty regions |
| ViewpointSelector (drone) | MGG | ≤ 10 Hz | rolling map, guidance | EGO goals; status |
| GlobalPlanner | MGG | ≤ 1 Hz, plus events | robot global map (§8), local status, CoverageLink state | guidance (target cell and coarse route); cell states; skeleton; trail |
| CoverageLink | SwarmDeck adapter | ~1 Hz while a peer is reachable | GlobalPlanner state, peers' digests, mesh connectivity | merged peer coverage, claims and skeleton; custody transfers |
| Mesh medium | ARGoS plugin plus sim bridge | sim tick | robot and base positions | connectivity (reachable, hops, rate) per pair |
| Flight supervisor (drone) | SwarmDeck | existing | battery, connectivity, trail | return, land, recharge; overrides the planners |

## 4. Ground local planning and execution

### 4.1 LocalMap
- **Window:** a rolling window of about 16 × 16 m, centred on the robot, in its odometry frame. Cells that scroll out of the window are forgotten.
- **Layers:**
  - **voxels**, for body checks: occupied, free or unknown;
  - **a 2.5D ground layer:** ground height, observed or unknown, and the certified windowed step-and-grade verdict.
- **Dirty regions.** Every update records which regions changed. A change invalidates every cached result whose spatial dependency reaches the changed region (turning-room discs, ground rays, frontier neighbours), not just the cells it touched. Admission bits on an invalidated result are withdrawn immediately. They are re-checked within the time budget, and nothing withdrawn can be used before that re-check.

### 4.2 Traversability costmap for Nav2
- MGG publishes its terrain verdict as Nav2's obstacle layer:

  | MGG verdict | Costmap value |
  |---|---|
  | refused (step, steep, overhang under the body band) | lethal |
  | admitted (including ramps) | free |
  | unknown | unknown |

- Nav2 adds live obstacle marking and clearing from raw sensor data, so other robots and people are still avoided. It never overrides MGG's terrain verdict.

### 4.3 Planning loop
- **When:** every 0.5–1 s and when the committed prefix becomes invalid.
- **Aim:** the global target, or the last useful coarse-route waypoint inside
  the rolling window for a distant target. Without guidance, wait; the local
  planner does not select frontiers or declare exploration complete.
- **Search:** one Dijkstra search on the world-aligned local grid. Rank reached
  cells by XY distance to the aim, then path cost and vertex id. Keep the first
  shortest path that passes `PathTurnCheck` and all footprint, terrain, no-go,
  standing-arrival and braking checks. No local gain scoring, turn-state detour
  search or shortcut search. Failure does not prove physical unreachability;
  a longer turn-compliant route may exist.
- **Output:** closest useful certified progress, capped at 10 m and at least
  one commitment unless terminal. No 6 m preference. A nearby observed exact
  goal may join the grid. A blocked or unknown goal may yield a safe partial
  path; only reaching the original goal on observed ground marks arrival. If
  both root and nearby aim are unobserved inside the standing disk, permit
  departure to a certified observed endpoint before requiring closer progress.
  An observed splice root and distant blocked goals keep the progress rule.
- **Reversing:** only without turning room, along the robot's recent track,
  bounded to three robot lengths and fully revalidated.

This policy was simplified at the operator's request on 2026-10-05. Path length
remains a reported metric, not a 6 m minimum acceptance threshold.

### 4.4 Splicing contract
- **Two parts.** Every LocalPath has a committed prefix (the part already handed to Nav2, about 1.5–2 s of driving) and an extension that starts exactly at the prefix's end.
- **One path.** The adapter sends prefix plus extension to `FollowPath` as one path, before the robot reaches the end of the prefix. Motion never stops between plans.
- **Identity.** Each path carries a sequence id, the map revision it was certified on, and the id of the prefix it extends.
- **Rejection.** The adapter rejects a path whose prefix id doesn't match the path currently executing, or whose map revision is older than the newest revision that invalidated its region.
- **Missed deadline.** If no extension arrives before the prefix ends, the robot stops at the end of the prefix, and the event is counted.
- **Breaking the commitment.** If a map change or a live obstacle makes the prefix itself unsafe, the commitment is broken: Nav2 slows or stops, and the planner replans immediately. Commitment never overrides safety.

### 4.5 Status
The local planner reports one of four statuses:

| Status | Meaning |
|---|---|
| `moving` | executing a path |
| `waiting_for_map` | required checks are still pending |
| `no_local_target` | retained for idle/wire compatibility; ground routing does not use it to declare exploration exhausted |
| `blocked` | the target can't be reached from here; carries the reason |

Only the global planner turns these into cell states.

## 5. Drone exploration (viewpoint selector + EGO)

### 5.1 Rolling voxel map
- **Window:** about 20 × 20 m horizontally, built from the drone's own scans and non-accumulating.
- **It moves vertically with the drone.** There is no fixed ceiling relative to the floor, so tall chambers and shafts come into view as the drone climbs or descends.
- **Clearance** is taken from observed surfaces. Unknown floor or ceiling is never treated as free for goals.

### 5.2 Frontier clusters
- **Frontier voxels** are free voxels next to unknown ones. They are updated only in dirty regions plus a one-voxel halo, so a neighbour's frontier status stays correct.
- **Clusters.** Frontiers are grouped into clusters, each with a few candidate viewpoints. A candidate must:
  - be free;
  - be inside the flight band relative to observed ground;
  - keep the 1.0 m dwell clearance;
  - see the cluster.
- **Gain** counts only the frontier voxels a viewpoint sees. Plain unknown volume doesn't count.

### 5.3 Goal selection
- **Choosing.** Inside the target cell from the global planner (an aerial cell, or the scouting front), take the viewpoint with the best gain per estimated flight time; flight time is distance plus the yaw change needed. The selector commits to it until it's reached, or its cluster disappears or becomes invalid.
- **Continuity.** Before arrival, the next viewpoint is chosen and handed to EGO, using the existing `drone-smooth` lookahead and handover with all its safety checks.
- **Far targets.** A target outside the window (a cell, or home) becomes a chain of goals along the skeleton or the drone's own trail, each handed over before the previous one is reached.

### 5.4 Kept and removed
- **Kept:**
  - EGO: collision avoidance, trajectory, occupied-start escape, the flight band at execution;
  - the adapter's safety rules: one clearance budget, departure rule, dwell 1.0 m, flight band on goals, scouting exclusions, landing and battery;
  - the cancel/drain fence and stale-plan rejection.
- **Removed:** MGG's aerial lattice, aerial body sweeps, aerial root recovery, aerial departure, lifted peer targets and the aerial tour reach cap.

### 5.5 Done and timing
- **Done for the drone** means all three of:
  - no aerial cell it owns or could take over;
  - no cell beyond the ground front left to scout;
  - nothing worth visiting in the window for several cycles.
- **Timing:** one selector cycle takes ≤ 100 ms on an Orin (incremental updates only, no path search).

## 6. Global planning (per robot)

### 6.1 Coverage grid
- **Cells:** 4 m × 4 m, indexed in the deployment frame (§8.3), with stable ids. Ground cells are one column; aerial cells are 3D, with 4 m layers.
- **States:**

  | State | Meaning |
  |---|---|
  | `unseen` | not observed yet |
  | `exploring` | partly observed; frontiers remain |
  | `covered` | no frontier left, and all required map and frontier work is complete at a recorded solution revision |
  | `blocked` | frontiers remain, but reaching them failed for a robot type; retried after a cool-down |
  | `unreachable` | every eligible robot type failed; counts as done; listed for the operator with the reason |

- **Per-cell fields:** eligibility (ground or air), solution revision, owner and claim version (§7).
- **Completeness rule:** pending work never makes a cell `covered` or `unreachable`. After a map correction, affected cells are recomputed before they can count as covered again.

### 6.2 Skeleton
- **Structure:** a sparse graph with one or two portal points per cell where the robot actually passed or saw a free passage, and edges between neighbouring cells.
- **Edges** come from the robot's own trail and from certified local routes.
- **Anchoring:** every point is stored relative to a pose-graph keyframe, so solution updates move the skeleton with the map.
- **Use:** the skeleton is the network for long routes and return home, and it is what gets shared with peers.

### 6.3 Trail home
The robot's own driven or flown trail, anchored to keyframes. Home is therefore always routable. A failure to route home raises an alert; it never blocks exploration.

### 6.4 Tour and commitment
- **Schedule:** at most once per second, or when a cell changes state.
- **Order:** the exploring cells this robot owns, by skeleton travel cost and expected gain, using greedy insertion.
- **Commitment:** the robot keeps its current target until it is covered or blocked, or until a better target appears. "Better" means a hysteresis margin, and switching only after a minimum time on the current target.
- **Battery** is decided only in the flight supervisor. The tour never discards targets because of distance home.

### 6.5 Done criterion
A robot is done only when no exploring or blocked cell remains that it owns or could take over. Ground global guidance owns that decision and emits COMPLETE; the session-fenced adapter stops motion immediately. It reports `locally_exhausted` to fleet coordination, or `complete` without a coordinator. Ground local routing does not prove exhaustion. The drone selector additionally requires `no_local_target` for several consecutive cycles.

Blocked cells are offered to other eligible robot types (§7.3) before they can become unreachable.

## 7. Fleet: sharing, partitioning, disconnection

### 7.1 CoverageLink message
Sent at about 1 Hz while any peer is reachable through the mesh. Each robot sends a versioned digest:
- **header:** robot id, boot epoch, sequence number, pose in the deployment frame;
- **changed cells:** cell id, state, owner, claim version; about 7 bytes each;
- **current target and claim bid:** cell id and the robot's computed travel cost;
- **skeleton changes:** new portal points and edges.

**Gap detection and recovery:**
- **Sequence gaps:** a receiver that sees one asks for the missing range.
- **Periodic summaries:** each robot also sends cell counts and a checksum per region, even while heartbeats keep arriving. A mismatch triggers a range request.
- **Restarts:** a restarted robot announces a new boot epoch, so peers reset its sequence numbers.

**Budget:** about 0.2–1 KB/s per robot.

### 7.2 Merging
- A peer's `covered` cell becomes covered locally. The robot no longer explores it, but may still drive through it.
- `exploring` and `unseen` merge by version.
- `blocked` stays specific to the robot type that failed.
- Peers' skeleton edges may be used for routing toward far regions. Local driving still relies only on the robot's own LocalMap.

### 7.3 Ownership and partitioning
- **Claims.** A cell is owned by the robot with the best bid. Bids are compared on the transmitted cost, with ties broken by the lower robot id. Claims are versioned.
- **Rebalancing.** Robots that hear each other rebalance in pairs: each releases the cells the other reaches notably more cheaply.
- **Expiry.** The claims of a robot that stays silent beyond a long timeout (several minutes) expire.
- **Out of comms.** A robot explores its own cells plus the nearest unclaimed ones, and resolves overlaps on reconnection.
- **Drone.**
  - It owns aerial-only cells, and ground robots never target them.
  - With no aerial cells left, it prefers cells beyond the ground robots' furthest progress.
- **Blocked cells.** A blocked cell is offered to other eligible robot types: the drone for air, Spot for slopes too steep for a Bunker.
- **Removed:** endpoint reservations, departure priorities, the fleet auction and full roadmap merging. Live collision safety stays with Nav2 and EGO, plus the existing peer-separation monitor.

### 7.4 Disconnection from the base
- **Definition:** a robot is disconnected when it has no mesh route to the base station. In the simulation this comes from the mesh medium; on robots, from batman-adv.
- **Behaviour:**
  1. A disconnected robot keeps exploring for `disconnected_explore_timeout_s` (default 600 s, per robot type).
  2. It then returns home along its trail.
  3. It stops returning as soon as it regains a route to the base, or meets another robot.
  4. Either way, it delivers or hands over its data, then resumes exploring.
- **Handover content:** coverage and skeleton, map data the operator hasn't received (keyframes and submaps), detections, status and alerts.
- **Custody transfer:**
  - The receiver acknowledges each item and stores and forwards it.
  - A receiver that is itself disconnected carries the data, and its own timeout eventually brings it back.
  - Items have ids and are deduplicated.
- **Battery** always takes priority. A drone that is disconnected and low on battery returns along its trail as far as it can.
- **Operator view:** "out of comms since …", then "data delivered via robot_N".

## 8. Maps

### 8.1 Levels

| Level | Built from | Corrected by | Used by |
|---|---|---|---|
| Rolling local map (MGG) | own scans, odometry frame | nothing (short-lived) | ground LocalPlanner, drone ViewpointSelector |
| Robot global map (MOLA submaps on the robot's Swarm-SLAM pose graph) | own keyframes | Swarm-SLAM: its own loop closures and inter-robot closures after rendezvous, with GNC outlier rejection | GlobalPlanner; the operator (per robot) |
| Fused fleet map | robot maps in one frame | the same Swarm-SLAM solution | operator view, reconstruction, placing peers' cells |

Driving uses only the rolling local map. A wrong closure, even before GNC drops it, can cause only redundant or recomputed coverage, never unsafe motion.

### 8.2 Inter-robot traffic
Swarm-SLAM descriptors, measurements and map data go through the mesh medium. They use the same store-and-forward custody handover (§7.4) when robots meet.

### 8.3 Requirements on the mapping side
1. A revision for each robot's solution, published with every change.
2. Each robot's deployment-frame transform, published with every change.
3. Stable cell ids in the deployment frame, from the surveyed start poses. A re-solve never renumbers cells.
4. PGO and closure checking never block odometry or the rolling map.
5. Robot maps are delivered to the operator over the mesh, with store and forward.

### 8.4 Swarm-SLAM verification task
- Check whether GNC is active in our configuration: solver, thresholds and minimum inlier set.
- Check whether SwarmDeck's own inter-robot pre-solve gate interferes with GNC or bypasses it. Explain why the il3 false closure persisted.
- Log and display each inter-robot closure: accepted or rejected, with its GNC weight.
- Add a simulation hook that injects a false closure, and measure whether it's rejected, how long that takes, and the effect on the robot maps.

## 9. Simulation communication and tooling

### 9.1 ARGoS `mesh_medium` plugin
- **Nodes and links.** The nodes are the robots plus the base station. A link exists between two nodes at most `range_m` apart (default 50 m); `unlimited` is a configuration option.
- **Per tick,** for every pair of nodes it computes:
  - reachability, through multi-hop routing;
  - hop count;
  - estimated rate: the minimum link rate on the path, where a link's rate falls with distance from 300 Mbps down to 2 Mbps at `range_m`, and the path rate is divided by the hop count.
- **Base station:** placed near the deployment area by default; configurable per scenario.
- **Later:** a line-of-sight or wall attenuation option.

### 9.2 Gating
The simulation bridge publishes connectivity, and the SwarmDeck simulation adapter delivers each message only between connected nodes.

| Traffic | Gated |
|---|---|
| Robot-to-robot: CoverageLink, `peer_poses`, Swarm-SLAM | first version |
| Operator traffic | later (phase 4) |

Bandwidth is capped per pair at first. Queueing and latency come later.

### 9.3 Network heatmap
In the simulation, each robot's `network` state entry is filled from the medium: route to the base, hop count, and available rate, in the existing format. The server's `NetworkGridAccumulator` heatmap then works unchanged.

### 9.4 Run scorer
Computes from a trial archive:
- area per robot per minute;
- revisit fraction (time in already-covered cells);
- idle and stopped time;
- goals reached vs failed;
- drone lead (the drone's maximum distance from start divided by the best ground robot's);
- false "done" (done declared while reachable frontiers remain);
- plan, selector and global planning times;
- mesh traffic per robot;
- cell overlap between robots;
- time spent following another robot.

### 9.5 Orin replay benchmark
Replays recorded inputs through the local planner, the selector and the global planner. It runs on the Orin to verify the timing targets.

## 10. Migration phases and acceptance

Every phase runs behind `exploration_architecture: v2 | legacy` until it passes acceptance. After that, the replaced legacy code is deleted.

"SubT acceptance" means 3 runs of 15 minutes in the 5-robot SubT scenario, with no teleop, scored by §9.4.

| Phase | Scope | Rough effort | Acceptance |
|---|---|---|---|
| **0. Tooling and comms** (in parallel with 1) | Run scorer; Orin replay benchmark; `mesh_medium` with robot-to-robot gating and the heatmap feed; the Swarm-SLAM verification task (§8.4) | 2–3 wk | The scorer reproduces the il3 numbers. Medium connectivity matches geometry in tests. An injected false closure is rejected, or its effect is quantified. |
| **1a. Ground local/global split** | §4 in full; Nav2 cut down to the controller plus the traversability costmap; continuous execution in the adapter; reservations no longer stop paths; today's global graph as temporary guidance | 4–5 wk | No-path ≤ 5 % of plans. Routes > 10 m reaching their end ≥ 80 %. ≤ 2 stops per 100 m. 0 planner-caused tilt trips. Orin p95 ≤ 300 ms. |
| **1b. Drone selector + EGO** | §5 in full; the aerial MGG code removed | 3 wk | The drone leaves the start area within 30 s. Revisit fraction ≤ 15 %. Selector ≤ 100 ms on an Orin. 0 collisions. |
| **2. Global planner v2** | §6 in full; battery decisions only in the flight supervisor | 3–4 wk | 0 false "done". Revisit fraction ≤ 10 % for the drone, ≤ 15 % for ground robots. Area per robot per minute +50 % over phase 1. |
| **3. Fleet** | §7 in full; the replaced coordination code removed | 4–5 wk | ≤ 1 KB/s per robot. Cell overlap ≤ 20 %. Following time ≤ 5 %. Drone lead ≥ 1.5 at 10 min. With the mesh on: ≥ 75 % of the unlimited-range area per minute, and every disconnected robot's data reaches the operator. |
| **4. Operator gating and hardware** | Gate operator traffic in the simulation; roll out to botman and aslan (Orin benchmark first), then the drone hardware | 2–3 wk | Simulation acceptance with operator gating on. On botman: a 15-minute autonomous exploration of the lab and corridors with no teleop. |

**Dependencies:**
- 1a and 1b run in parallel.
- 2 needs both 1a and 1b.
- 3 needs 2 and the mesh medium.

**Total:** roughly 5–6 months of engineering, or about 3–4 months elapsed with parallel lanes.

Each phase gets its own implementation plan, and is carried out through the lane process: TDD, cross-family review and gates.

## 11. Risks and open points
- **Equivalence of local search (1a).** The certified turn and footprint validator stays until a replacement proves equivalent. Any reduction in refusals must come from a longer horizon and better observations, not from looser checks.
- **Nav2 controller tuning** per platform: MPPI vs RPP. Spot and humanoids through `cmd_vel` need validating in the simulation.
- **Incremental invalidation** correctness: dependency halos (§4.1, §5.2) need dedicated tests.
- **GNC behaviour** in our configuration is unverified until the §8.4 task is done.
- **Orin timing** is projected from x86 measurements until the phase 0 benchmark exists.
- **Communication realism.** A distance-only disk is optimistic in tunnels. Line-of-sight attenuation is a later option, and can be calibrated with the real-robot signal heatmap.

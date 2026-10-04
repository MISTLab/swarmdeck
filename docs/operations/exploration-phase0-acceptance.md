# Exploration phase 0: false-closure verification

This is a simulation experiment, not a hardware injection interface. GNC solver,
noise and rejection thresholds are unchanged. An ambiguous first link can move
an entire robot map without violating its internal constraints. A retained first
link is **not** evidence of a rejection or independent verification.

## Local qualification

From the repository root:

```sh
export PY=/home/beltrame/Projects/swarmdeck/server/.venv/bin/python
export PYTHONPATH="$PWD/server:$PWD/adapters:$PWD"
"$PY" -m pytest -q autonomy/tests/test_cslam_injection.py
IL3_EVIDENCE=/tmp/swarmdeck-lanes/explore-arch/evidence/il3 "$PY" -m pytest -q tests/deployment/test_exploration_score.py -k il3_full
"$PY" -m pytest -q swarmdeck_ros/src/swarmdeck_sim/test/test_make_argos_session.py -k mesh

docker build -f deploy/docker/Dockerfile.cslam -t swarmdeck-cslam-phase0 .
docker run --rm --network none -v "$PWD/deploy/cslam/tests:/tests:ro" --entrypoint bash swarmdeck-cslam-phase0 -lc 'source /opt/ros/jazzy/setup.bash; source /cslam_ws/install/setup.bash; cmake -S /tests/native -B /tmp/t && cmake --build /tmp/t -j3 && ctest --test-dir /tmp/t --output-on-failure'
docker run --rm --network none --entrypoint bash swarmdeck-cslam-phase0 -lc 'source /opt/ros/jazzy/setup.bash; source /cslam_ws/install/setup.bash; cd /app; PYTHONPATH=/app:$PYTHONPATH python3 -m autonomy.cslam_injection --help'
```

The native suite includes:

- `FalseClosure.RedundantWrongMeasurementRejectedOrQuantified`: an established
  correct link plus a redundant +10 m / +20 degree measurement; the actual backend
  must gate-refuse it or assign a final GNC weight below 0.5.
- `FalseClosure.FirstLinkAmbiguityQuantifiesMapDisplacement`: the wrong measurement
  is the first inter-robot link. The backend retains it; fixed keyframe landmarks
  have a finite, positive RMS and maximum displacement, printed with diagnostics.

Native tests do not prove end-to-end simulated delivery. Mesh geometry is checked
separately by the existing ARGoS suite:

```sh
docker build -f deploy/docker/Dockerfile.argos --target build -t swarmdeck-argos-phase0-build .
docker run --rm --network none --entrypoint bash swarmdeck-argos-phase0-build -lc 'ctest --test-dir /src/swarmdeck/argos-build --output-on-failure'
```

## Injection manifest and safety

Store `injection.json` in the trial archive, and pipe that same file to the peer
CLI. Example (replace the identities/transform with a valid reference measurement
from this running mission and map lifetime at a **new endpoint pair**, not a
closure that was already inserted):

```json
{
  "experiment_id": "phase0-1",
  "capture_provider": "simulation",
  "mission_id": "12345678-1234-4234-8234-567812345678",
  "robot_map_epochs": [2, 3],
  "translation_error_m": [10.0, 0.0, 0.0],
  "yaw_error_rad": 0.3490658503988659,
  "baseline": {
    "robot0_id": 0, "robot0_keyframe_id": 10,
    "robot1_id": 1, "robot1_keyframe_id": 20,
    "success": true,
    "transform": {
      "translation": {"x": 1.0, "y": 2.0, "z": 3.0},
      "rotation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
    },
    "mission_id": "12345678-1234-4234-8234-567812345678",
    "publisher_robot_id": 0,
    "map_epoch": 2,
    "robot_map_epochs": [2, 3],
    "stamp_ns": 100
  }
}
```

Use the entire fleet's epoch vector, not only the example's two entries. The
baseline remains unchanged; endpoints/epochs remain unchanged on the injected
wire. Translation is added in the measurement frame; yaw is pre-multiplied.
`stamp_ns` is an immutable registration identity sampled from the peer's ROS
**simulation clock** immediately before claiming the injection, like ordinary
C-SLAM registrations. The builder takes keyword-only `registration_ns`; missing,
non-positive or non-integer values fail closed without a claim or publication.
There is no wall-clock fallback. For a valid supplied clock, the stamp is
`max(registration_ns, baseline.stamp_ns + 1)`, keeping it newer than the baseline
without placing it after all future simulated registrations. Registration time
is distinct from the separately observed simulation delivery time.

The CLI checks all of:

- `--simulation` and `--confirm-injection` equal to the manifest experiment ID;
- peer environment `SWARMDECK_CAPTURE_PROVIDER=simulation`,
  `SWARMDECK_USE_SIM_TIME=true`, `SWARMDECK_EXPLORATION_ARCHITECTURE=v2`, mission,
  peer index and standard `robot_N` names;
- the running `/rN/onboard_mapper/get_parameters` provider, simulated time, mesh
  enablement, mission and local epoch;
- the live `$SWARMDECK_MAP_STORE/<mission>/<robot>/peer-epochs.lidar.json` mission,
  robot index and epoch vector. The default store is `/maps`.

These checks are repeated after discovery, immediately before publication. A
missing parameter service or epoch file fails closed. The CLI also requires a
current-epoch Task-10 closure archive and refuses any endpoint pair appearing in
it (including previously gate-refused pairs), in either orientation. It watches
mesh rx closure traffic from every source during discovery and adds observed
pairs to this conservative refusal set, then re-reads the archive before claiming.

**C-SLAM preprocessing deduplicates same-endpoint links before gating.** A fresh
registration stamp does not make such a link separately evaluable. The native
redundant test therefore establishes connectivity through a different pair before
injecting the new pair. Never use an already-inserted closure as the baseline.
The archive/rx check is bounded evidence, not an atomic graph-absence oracle: an
unsolved registration or racing packet can still escape it. No active
`get_pose_graph` request is sent, because that would mutate optimizer ownership.
A same-pair submission that gets through produces a receipt without a matching
injected-registration decision; the scorer leaves the decision/rejection unknown.

A later epoch change is
also fenced by the backend's existing wire validation. No legacy shared topic is
used: the single publish goes to
`/swarmdeck/mesh/tx/robot_N/cslam_inter_robot_loop_closure`.

A hash of mission/experiment names a persistent, exclusive claim under the peer's
`injection_claims/`. The claim stores the manifest and actual wire message and is
fsynced before publication. A second process/attempt refuses to publish even if
the first crashed. Never delete a claim to retry: use a new experiment ID and
report the interrupted attempt. Exit 2 means already claimed; exit 3 means a
publication was attempted but no receipt was observed within five wall seconds.

## Delivery, decisions and map evidence

The CLI listens to its own directional mesh **rx** before injecting. It writes
`injection_receipts/<claim-hash>.json` only after receiving that registration back
through the relay, matching both the stamp and original endpoint pair (multiple
pairs can share one simulation-clock tick). This establishes delivery to that
peer's receive channel, not
solver adoption or delivery to every fleet member. Receipt schema:

```json
{
  "experiment_id": "phase0-1",
  "mission_id": "12345678-1234-4234-8234-567812345678",
  "robot_map_epochs": [2, 3],
  "stamp_ns": 10000000000,
  "sim_s": 10.0,
  "solution_order": null,
  "recipient": "robot_0",
  "evidence": "mesh_rx"
}
```

The recorder already archives the complete mission's peer-map directory, including
claims, receipts and Task-10 `closure_records/<run>/*.json`. For a reduced fixture,
a receipt can be placed at `injection-receipt.json`, and the unchanged per-solve
archives under `closure_records/`. A tx claim is never used as a receipt.
`solution_order` is optional: use it only if actually observed at receipt time,
never manufacture a zero clock.

`exploration_score.py` adds `closure_experiment` alongside the existing metrics:

- delivery and decision `sim_s`, gate decision, trusted/final weights, closure ID;
- first rejection latency in seconds, and solver-round latency only if a
  pre-delivery order and every intervening same-optimizer solve are recorded.
  A pre-delivery Task-10 record can supply the order when the receipt cannot.
  Lamport-clock subtraction alone is not a round measurement;
- per robot: RMS/max displacement, common landmark count, before/after simulated
  times, independent adoption outcome, completeness and unknown reasons.

A record matches only through Task-10's ID (mission, endpoints, **injected**
registration stamp and solve order), with the exact mission/epoch vector. The
scorer orders endpoints as the gate does (lower robot first), including when the
injecting peer's robot index is higher than its partner's.
Gate rejection has no final GNC weight. Adoption remains independent. Records
from another lifetime, a different registration, or beyond the 60 s observation
window cannot claim a timely rejection. With no rejection, `rejected` and
rejection latency stay null; measured map effects are still reported.

Landmarks are **fixed own-submap origins**, not fused occupancy cells or moving
robot positions. They use the existing recorder snapshot `source.json.gz`, its
index hash, stable `submap_id` (robot/session/sequence), `T_component_submap`, fleet
mapping authority and surveyed `world_from_navigation`. Session IDs must equal
`robot_run_id(mission, robot, epoch)`. The latest pre-delivery snapshot and first
snapshot at/after rejection (or delivery +60 s without rejection) are compared in
the surveyed world frame, using only common identities. Their displacements do
not isolate this injection from other concurrent optimization inputs. Missing
snapshots, calibration, stable landmarks or per-robot adoption remain null with
reasons, never zero. Corrupt source hashes or unsafe archives fail scoring.

## Pending authorized acceptance

Do not start these commands without simulation authorization. The C8 scenario is
owned by p1a and must be integrated first. While capture is running, prepare the
manifest and set `TRIAL` to that archive and `PEER_CONTAINER` to its source peer.
Ensure a coherent pre-injection snapshot exists and leave **at least 60 simulated
seconds plus a post-injection snapshot** before capture ends.

```sh
python3 tools/sim_trial.py run --scenario configs/5robot_subt_drone_v2.yaml --build --minutes 15 --label p0-acc-1
# During capture:
docker exec -i "$PEER_CONTAINER" bash -lc 'source /opt/ros/jazzy/setup.bash; source /cslam_ws/install/setup.bash; cd /app; python3 -m autonomy.cslam_injection --manifest - --simulation --confirm-injection phase0-1' < "$TRIAL/injection.json"
# After capture and at least 60 simulated seconds:
python3 tools/replay_bundle.py "$TRIAL" --robot robot_0 --output "$TRIAL/replay-robot_0"
"$PY" tools/exploration_score.py "$TRIAL" --output "$TRIAL/exploration-score.json"
```

Acceptance requires il3 regression agreement, mesh geometry agreement, and an
actually delivered injection with either a measured rejection or quantified map
effect. Unknown or missing evidence is not an acceptance pass. First-link
ambiguity must be reported as retained/quantified, not labelled rejected.

## Deferred to integration: MGG image pins

The three MGG consumers (`Dockerfile.mgg`, `.sim`, `.robot-ros2`) use temporary
p0 lane SHA `aef11c9f8407337f790ae083c57111fbc685e619`, containing Tasks 6a and 8.
It is not the merged release pin and is not yet on GitHub. No image requiring
that unpushed SHA was built. At integration replace all three pins (and the
pin-coherence test) with the merged SHA, and update the historical MGG pin in
`docs/operations/current-stack.md` at that point. That file intentionally remains
outside Task 11's temporary-pin change. Merge the sibling C7a MGG image packaging
first: this p0 image currently copies `drone_config` but not `peer_coordination`
or the architecture resolver, so the namespace import smoke remains an explicit
integration dependency. Then rebuild:

```sh
docker build -f deploy/docker/Dockerfile.mgg -t swarmdeck-mgg-phase0 .
docker build -f deploy/docker/Dockerfile.sim -t swarmdeck-sim-phase0 .
docker build -f deploy/docker/Dockerfile.robot-ros2 -t swarmdeck-robot-ros2-phase0 .
for image in swarmdeck-mgg-phase0 swarmdeck-sim-phase0 swarmdeck-robot-ros2-phase0; do
  docker run --rm --network none --entrypoint bash "$image" -lc 'source /opt/ros/$ROS_DISTRO/setup.bash; for setup in /opt/mgg/ros2/install/setup.bash /app/swarmdeck_ros/install/setup.bash /opt/swarmdeck-mgg-msgs/setup.bash; do if test -f "$setup"; then source "$setup"; fi; done; PYTHONPATH=/app:$PYTHONPATH python3 -c "import adapters.drone_config, adapters.peer_coordination, adapters.exploration_architecture; from mgg_msgs.msg import ExecutionPathMode"'
done
```

The same three smoke commands are automated (and otherwise explicitly skipped) by:

```sh
PHASE0_PINNED_IMAGE_SMOKE=1 "$PY" -m pytest -q autonomy/tests/test_cslam_injection.py -k pinned_image_smoke
```

C-SLAM is built separately and does not need that unpushed MGG revision.

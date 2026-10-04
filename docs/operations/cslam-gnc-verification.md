# Swarm-SLAM GNC configuration and pre-solve verification

## Scope and evidence

Task 9 instruments the existing solver; it changes no optimization parameters,
noise models, admission rules or adoption policy. The patch is
`deploy/patches/cslam-gnc-configuration-evidence.patch`, applied after the gate
and noise patches in `deploy/docker/Dockerfile.cslam`; the mesh patch stays last.

`OptimizationResult.closure_diagnostics_json` now contains a
`gnc_configuration` object for the final solve and another under
`trusted_pre_solve.gnc_configuration`. Each records:

- `solver` (LM, from the GNC base optimizer type) and `loss_family`;
- `threshold_mode: per_factor_whitened_cost` and `threshold_values`: distinct
  actual threshold values with factor counts, as `[{value, count}, ...]`;
- `convergence`: GNC maximum iterations, mu step, relative cost tolerance,
  binary-weight tolerance, and LM iteration/error tolerances;
- `known_inliers`: per-kind `{count, min_weight, max_weight}` summaries;
- `known_inlier_exceptions`: explicit `{index, kind, weight}` entries only for
  weights other than 1 or kinds other than odometry, pose prior or attitude prior;
- `factor_counts`: total, odometry, pose prior, attitude prior, intra-closure,
  inter-closure and other factors;
- `frontend_min_inliers`: the runtime ROS parameter
  `frontend.registration_min_inliers`, or null with
  `frontend_min_inliers_reason: parameter_unavailable` when absent.

The deployed `cslam_lidar.yaml` sets that frontend value to **18**. It is a
TEASER registration match-count threshold, not a GNC inlier set, probability,
residual threshold or factor count. The backend declares the same parameter
so its YAML override can be read; it does not configure the frontend.

Parameters come from `GncOptimizer::getParams()`. In GTSAM 4.2 the thresholds
are **not** members of `GncParams`; they are read from
`getInlierCostThresholds()`. The unchanged constructor uses the chi-square
threshold at probability 0.99, dependent on each factor's dimension. Evidence
records the actual cost thresholds, not a guessed common scalar. Factor error
is the half squared whitened residual. Default GNC uses TLS, 100 iterations,
mu step 1.4, relative cost tolerance 1e-5 and weight tolerance 1e-4; the runtime
record, rather than these documented defaults, is authoritative.

### Compact peer evidence (approved plan deviation)

The supervisor approved replacing the plan's full per-factor known-inlier
indices with the summaries and exception indices above; no separate debug topic
is added. The same compact representation is used for trusted and final solves.
Every peer receives the joint-graph diagnostics with its optimized estimates,
so enumerating ordinary odometry and per-pose attitude priors twice can exceed
the mesh's one-second byte budget and drop the entire message as `oversize`.
Distinct thresholds and normal known-inlier summaries grow only in their count
digit widths, not by one record per pose. Exact anomalous weights and unexpected
protected kinds retain their indices rather than silently disappearing.

`GncConfiguration.CompactEvidenceFor1000Poses` checks a 1000-pose graph with
999 odometry factors, 1000 attitude priors and one pose prior. Its configuration
block is 907 bytes, below a fixed 2048-byte limit, and grows by at most 64 bytes
relative to 10 poses. `GncConfiguration.ExceptionsRetainIndices` injects a 0.25
odometry weight and an unexpectedly protected intra-closure; both retain their
indices. These checks bound normal added configuration evidence, not the
complete `OptimizationResult`: existing closure records, exceptional weights
and distinct custom thresholds can still grow with their respective counts.

## Decision path

1. **Frontend registration** produces a candidate after TEASER and the other
   registration checks. Passing the frontend does not establish global
   consistency.
2. **Pre-solve gate**, `gate_inter_robot_closures` in
   `deploy/cslam/include/cslam/back_end/inter_robot_gate.h`: inter-robot
   candidates are ordered by measurement stamp and endpoints, deduplicated,
   and separated from local factors. Edges connecting previously disconnected
   components become `first_link` edges in the trusted graph.
3. **First-link seeding**: an immutable gravity-aligned canonical gauge replaces
   the elected optimizer's feedback pose prior in the trusted solve. The seed
   traverses odometry before first links before intra-robot edges. Both solves
   protect odometry and priors as known inliers with weight 1. First links are
   **not** known inliers; nevertheless an otherwise unconstrained rigid
   component can fit a wrong first link perfectly. `first_link: true` and
   `independently_verified: false` make that ambiguity explicit. A high GNC
   weight for such a link is not independent verification or a gate rejection.
4. **Trusted GNC** computes a reference from local factors and first links.
   Remaining candidates are checked against path-dependent translation and
   rotation bounds. `refused` candidates are not passed to the final GNC solve
   and have **no final GNC weight**, rather than weight zero.
5. **PCM re-admission**: two refused candidates for the same robot pair can
   become `pcm_admitted` when distinct endpoints on both trajectories are far
   enough apart and their relative cycle agrees. Defaults require 30 m
   separation, translation error at most 1 m and rotation at most 3 degrees;
   deployed parameter overrides win. Duplicates and transitive clusters do
   not supply this confirmation. This is relative consistency, not ground
   truth: correlated aliases can still agree.
6. **Final GNC**, `DecentralizedPGO::optimize`: uses the gated graph and trusted
   reference, protects odometry/pose/attitude priors, and can downweight the
   admitted inter- and intra-robot closures. Exception indices refer to each
   solve's own graph; never join weights by index across solves.
7. **Adoption guard**, `autonomy/cslam.py::CslamMapper.solution`: mission, epoch, participant and solution-order checks precede
   adoption. Adjacent optimized relative poses are checked against odometry;
   simulation also checks cumulative deformation in the robot's own key-0
   frame. Inconsistent results increment `solution_results_rejected_inconsistent`
   without replacing adopted/deferred poses. Consistent results may still be
   deferred by the adoption interval or unchanged. A rigidly wrong component
   placement preserves local relative poses and need not fail this guard.

`independently_verified` denotes a successful redundant gate/PCM check, not
external ground-truth verification. It is false for first links and refusals.
No UI or closure-status classification is added here (Task 10 owns that).

## What can be concluded about il3?

The il3 archive has no per-solve GNC weights/configuration joined to every gate
decision and adopted solution. Therefore it cannot establish why its false
closure persisted. Possible causes remain **hypotheses**:

- a false first link seeded an otherwise unconstrained component;
- correlated aliases agreed with each other or passed PCM;
- GNC converged to an alias-consistent basin;
- a wrong rigid placement preserved odometry and passed the adoption guard.

The missing artifact is an archived, versioned `OptimizationResult` sequence
containing both configuration blocks, trusted and final closure weights,
measurement-stamped gate decisions, solution order and the consumer's adoption
outcome. Do not label an il3 closure GNC-rejected or assign it a zero weight in
its absence. Controlled false-closure injection is Task 11, not evidence
already collected by this task.

## Reproduce locally

```bash
export PY=/home/beltrame/Projects/swarmdeck/server/.venv/bin/python
export PYTHONPATH="$PWD/server:$PWD/adapters:$PWD"
docker build -f deploy/docker/Dockerfile.cslam -t swarmdeck-cslam-phase0 .
docker run --rm --network none -v "$PWD/deploy/cslam/tests:/tests:ro" \
  --entrypoint bash swarmdeck-cslam-phase0 -lc \
  'source /opt/ros/jazzy/setup.bash; source /cslam_ws/install/setup.bash; cmake -S /tests/native -B /tmp/t && cmake --build /tmp/t -j3 && ctest --test-dir /tmp/t --output-on-failure'
"$PY" -m pytest -q tests/deployment/test_cslam_gnc_configuration.py
```

The native suite includes `GncConfiguration.BothSolvesProtectOdometryAndPriors`,
`GncConfiguration.InterClosuresRemainRejectable`, and
`GncConfiguration.FirstLinkIsNotIndependentEvidence`, exercising the actual
patched backend. The serializer regression also changes runtime GNC settings
and thresholds to prove evidence is not hardcoded. The original pre-Task-9
native assertions remain intact. The backend tests pass the installed
`cslam_lidar.yaml` through `--ros-args --params-file`, leaving declaration of
`frontend.registration_min_inliers` to the production constructor. The pytest
invokes the built image without network access and checks both live blocks:
after removing `frontend_min_inliers`, no numeric field anywhere equals 18.
A missing/stale image or missing YAML parameter is a failure, not a passing skip.

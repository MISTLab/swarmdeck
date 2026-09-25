# Drone scout

The simulated drone scout (design: `docs/superpowers/specs/2026-09-25-drone-scout-design.md`).

## Pins

| Component | Repository | Branch | Pin |
|---|---|---|---|
| EGO-Planner-Swarm | https://github.com/MISTLab/ego-planner-swarm (fork of ZJU-FAST-Lab/ego-planner-swarm `ros2_version`) | `swarmdeck` | `EGO_REV` in `deploy/docker/Dockerfile.drone` |
| ARGoS | https://github.com/beltrame/argos3 | `drone-scout` | `ARGOS_REF` in `deploy/docker/Dockerfile.argos` and `deploy/compose/docker-compose.yml` |

EGO-Planner-Swarm is GPL-3.0. It runs in the `drone` container as separate ROS
nodes and exchanges only topics with SwarmDeck.

## Building

    docker build -f deploy/docker/Dockerfile.drone -t swarmdeck-drone:local .

The fork's own tests run on tuf in the `deps` stage (`swarmdeck-drone-deps:jazzy`)
with `docker run --rm`, `MAKEFLAGS=-j3` and one colcon worker.

## Measurements

| Date | Revision | What | Result |
|---|---|---|---|
| 2026-09-25 | SwarmDeck `0950428`, `EGO_REV` `7d2e98a` | Jazzy build of ego_planner (planner packages + quadrotor_msgs) | builds; 1 mechanical fix (`cv_bridge/cv_bridge.h` → `cv_bridge.hpp`) |
| 2026-09-25 | SwarmDeck `e6208bb`, `EGO_REV` `7d2e98a` | FastDDS probe, 60 s, perfect tracker (run 1) | rate_hz 99.99, gap_p99_s 0.0103, age_p99_s 0.00049, bspline_rate_hz 1.02, legs 6; healthy |
| 2026-09-25 | SwarmDeck `e6208bb`, `EGO_REV` `7d2e98a` | FastDDS probe, 60 s, perfect tracker (run 2) | rate_hz 99.98, gap_p99_s 0.0103, age_p99_s 0.00047, bspline_rate_hz 1.02, legs 6; healthy |
| 2026-09-25 | SwarmDeck `e6208bb`, `EGO_REV` `7d2e98a` | FastDDS probe, 60 s, perfect tracker (run 3) | rate_hz 99.98, gap_p99_s 0.0103, age_p99_s 0.00042, bspline_rate_hz 1.00, legs 6; healthy |

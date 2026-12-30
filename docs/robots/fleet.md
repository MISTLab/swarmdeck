# Physical fleet

These entries describe repository profiles, not verified live robot state.
Use [deployment verification](../../deploy/robots/README.md) after bring-up.

| Robot ID | Platform | Compute / ROS | Localization / Odom | Sensors | Deploy target |
|---|---|---|---|---|---|
| `tars_0` | AgileX Scout Mini | Jetson AGX Xavier, ROS 1 Noetic | LVI-SAM / filtered odometry | Ouster OS1, VectorNav, RealSense D435 | `scout` (`192.168.1.230`) |
| `botman_0` | AgileX Bunker | Jetson AGX Orin, ROS 2 Humble | SuperOdometry | Ouster OS1-128, OAK-D Pro RGB-D | `botman@botman.local` |
| `aslan_0` | AgileX Bunker | Jetson AGX Orin, ROS 2 Humble | SuperOdometry | Ouster OS0-64, VectorNav, OAK-D | `aslan@aslan.local` |
| `spot_0` | Boston Dynamics Spot | Jetson AGX Orin, ROS 2 Humble | LIO-SAM | Ouster, VectorNav, RealSense D435 | `spot` (`192.168.1.192`) |
| `asimov_0` | Unitree G1 | Native Foxy/Unitree bridge + Humble containers | Native onboard localization | Mid-360 and camera; verify mount conventions | `asimov` |

## Robot Contract & Data Flow

Each robot can run its own local SLAM (LVI-SAM, SuperOdometry, LIO-SAM) or filtered odometry to produce a good local pose. Check the selected profile for the streams it provides.

1. **Odometry & Pose**: 5 Hz continuous pose stream (`robot_state` via `WS /adapter`).
2. **Mapping**: peer keyframes, corrected placements and mission-scoped replicas where supported.
3. **Video Stream**: H.264 camera video stream ingested via RTSP (`:8554/<robot_id>`).
4. **Operational Metadata**: Battery percentage, Wi-Fi link quality, object detections, nav status, and planned paths.

Verify peer capture, frame conventions and local navigation on the selected
hardware profile. [Current stack](../operations/current-stack.md) describes
the peer Swarm-SLAM, MOLA and MGG prerequisites. The browser's shared display
frame does not replace onboard odometry.

The operator/server address is `BACKEND_HOST` in `deploy/fleet.env`. Hardware
profiles keep their documented ROS domains separate. Video uses RTSP ingest on
8554 and WHEP/WebRTC on 8889; a Zenoh router may use TCP 7447.

See [hardware bring-up](../operations/hardware-bringup.md) for the common
procedure and the per-robot pages for prerequisites and safety exceptions.

The Fleet footer also offers full deployment by robot profile when Cortex is
running with `CORTEX_DEPLOY_ENABLED=true`. Deploy runs the same sync/build/restart/verify
workflow as `make deploy ROBOT=aslan` and displays its status and log.
See [Cortex deployment setup](../../agent/README.md#fleet-deployment-control).

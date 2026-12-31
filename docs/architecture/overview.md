# SwarmDeck Architecture

SwarmDeck connects heterogeneous robots to a web dashboard without ROS on the
server or browser.

```mermaid
flowchart TB
    UI["Browser UI (:5173)<br/>Svelte 5 · Canvas 2D · WebGL2 3D"]
    Server["FastAPI server (:8080)<br/>Fleet · Maps · Events · API"]
    Peer["Peer Swarm-SLAM"]
    MOLA["Native MOLA"]
    MGG["MGG"]
    ROS2["ROS 2 adapter<br/>Botman · Aslan · Spot"]
    ROS1["ROS 1 adapter<br/>Scout Mini"]
    Sim["Simulation adapter"]
    Mock["Synthetic adapter"]
    Detector["YOLOE perception sidecar"]
    Media["MediaMTX (:8554 / :8889)"]

    UI <-->|REST / WebSocket| Server
    Sim --> Peer
    ROS2 --> Peer
    Peer -->|Snapshots| MOLA
    MOLA -->|Occupancy products| MGG
    MGG -->|Paths| Sim
    Peer -->|Replicas| Server
    ROS2 <-->|Adapter protocol + keyframes| Server
    ROS1 <-->|Adapter protocol + keyframes| Server
    Sim <-->|Adapter protocol + keyframes| Server
    Mock <-->|Adapter protocol| Server
    ROS2 <-->|Inference| Detector
    ROS1 <-->|Inference| Detector
    Sim <-->|Inference| Detector
    ROS2 -->|RTSP| Media
    ROS1 -->|RTSP| Media
    Sim -->|RTSP| Media
    Media -->|WHEP / WebRTC| UI
```

## 1. System Components

### A. SwarmDeck Server (`server/`)

- FastAPI, WebSockets, and NumPy; no `rclpy` or `rospy`.
- Fleet registry for identity, capabilities, telemetry, liveness, and commands.
- Replica and map catalogue services for mission-scoped visualization.
- Detection review, persistent settings, and timestamped event logging.
- Runs in its own virtual environment (Python 3.10+, NumPy 2.x).

### B. User Interface (`ui/`)

Svelte 5 renders the 2D occupancy map and a Three.js 3D view. It consumes
REST/WebSocket state and WHEP/WebRTC video, with HLS support and stream/link
diagnostics.

### C. Protocol Adapters (`adapters/`)

- `adapter_ros1`: ROS 1 Noetic hardware, including Scout/LVI-SAM.
- `adapter_ros2`: ROS 2 Humble/Jazzy hardware, including Bunker and Spot.
- `adapter_sim`: simulated fleet with planar/3D keyframe extraction. Backed by
  ARGoS by default; see [simulation](simulation.md).
- `adapter_mock`: synthetic fleet without ROS or a GPU.

All use the same [wire protocol](../../adapters/protocol/README.md).

### D. Mapping and planning

Each peer maintains its own graph and reports frame corrections. Native MOLA
consumes compatible snapshots. MGG queries occupancy products and plans in
each robot's continuous odometry frame. The server presents replicas without
controlling the optimizer. See [current stack](../operations/current-stack.md)
for supported configurations, including hardware prerequisites.

### E. Optional IDEaS gateway

[IDEaS](../../scripts/IDEAS-DEMO.md) adds a loopback experimenter console
and a restricted participant endpoint for simulated missions. The gateway
checks the live fleet, mission and scenario digest before accepting a managed
trial. World poses supply scoring and replay data only. Keep the unfiltered
server and the private station URL outside the participant network.

## 2. Coordinate Frames & Transforms

SwarmDeck standardizes coordinate frames across heterogeneous robots:

| Frame | Scope | Description |
|---|---|---|
| shared/world | Deployment | Display-only placement for replicas. |
| `robot/odom` | Robot | Continuous navigation and planning frame. |
| `base_link` | Robot | Chassis frame. |
| sensor frames | Robot | Camera, lidar, and IMU frames. |

### Transform and correction conventions

- **Direction**: Every transform `T_a_b` maps coordinates in frame `b` into
  frame `a` ($p_a = T_{a\_b} \cdot p_b$).
- **Navigation**: MGG plans in each robot's continuous odometry frame.
- **Corrections**: Peer Swarm-SLAM publishes `T_component_navigation` as data;
  it never creates a competing map-to-odometry TF edge.
- **Products**: MOLA consumes peer snapshots and publishes the occupancy
  products queried by MGG. Swarm-SLAM is the only backend.


### Safety boundary

The `reset` capability is strictly simulation-only (`adapter_sim`, `mock_adapter`). Hardware
adapters must never advertise or implement `reset`.

### Fleet deployment control

The Fleet deployment control calls Cortex over `/api/agent/deployments`.
Cortex executes the repository Makefile through its operator workspace and SSH
credentials, independently of model providers; fleet server telemetry continues
during deployment. See [deployment controls](../../agent/README.md#fleet-deployment-control).

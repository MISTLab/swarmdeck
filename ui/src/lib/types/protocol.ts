/**
 * SwarmDeck protocol v1 — GUI side.
 * Mirrors adapters/protocol/README.md. Keep in sync with server/schemas/.
 */

export const PROTOCOL_VERSION = 1;

/**
 * `reset` is simulation-only: it means "teleport to spawn and forget the map",
 * which no physical robot can honour. The reset control is gated on some robot
 * advertising it, which is what keeps it off a hardware dashboard.
 */
export type Capability =
  | 'navigate'
  | 'plan_objective'
  | 'map'
  | 'camera'
  | 'battery'
  | 'network'
  | 'estop'
  | 'reset'
  | 'body'
  | 'explore'
  /** A drone: takes flight_command and reports robot_state.flight. */
  | 'flight'
  /** Projects a click on the camera view onto the ground (camera goals). */
  | 'project_pixel';
export type NavStatus = 'idle' | 'active' | 'succeeded' | 'failed' | 'cancelled';
// `recover` is the adapter reversing a robot out of a pose Nav2 could not plan
// from. It moves on its own, briefly and without an operator command, so it has
// to be a mode the GUI can name rather than an unexplained lurch.
export type RobotMode = 'idle' | 'nav' | 'teleop' | 'estop' | 'recover' | 'explore';
export type AlertLevel = 'info' | 'warn' | 'critical';

export type FlightState =
  | 'landed'
  | 'taking_off'
  | 'flying'
  | 'returning'
  | 'landing'
  | 'emergency_landing';

export interface FlightAlert {
  code: string;
  level: AlertLevel;
  message: string;
}

/** A drone's flight and battery, as its adapter reports them. */
export interface FlightTelemetry {
  state: FlightState;
  battery_pct: number;
  /** Flight time left at cruise speed, seconds. */
  remaining_s: number;
  /** Time needed to fly home and land, reserve included, seconds. */
  needed_home_s: number | null;
  margin_s: number | null;
  margin_warning: boolean;
  recharge_remaining_s: number | null;
  auto_relaunch: boolean;
  /** 'explore_region' while on an operator task. */
  operator_task: string | null;
  height_m: number | null;
  alerts: FlightAlert[];
  takeoff_ready?: boolean;
  takeoff_reason?: string | null;
}

export interface Pose {
  x: number;
  y: number;
  /** Metres in the declared map frame when the producer has 3D authority. */
  z?: number;
  yaw: number;
}

export interface Point {
  x: number;
  y: number;
  /** Metres in the declared map frame; omitted by planar/legacy producers. */
  z?: number;
}

/**
 * A robot's mapping authority as the server validated it
 * (`autonomy/live_mapping.py`), without the routes, which robot_state sends
 * only at the top level. The pose is in the robot's navigation frame.
 */
export interface LiveMapping {
  robot_id: string;
  mission_id: string;
  component_id: string;
  navigation_frame: string;
  robot_map_epoch: number;
  run_id: string;
  solution_order: [number, number];
  T_component_navigation: number[][];
  /** Seconds since the robot last heard its authority, when it sent this. */
  authority_age_s: number;
  /**
   * How old the authority was when the server sent this message: the robot's
   * `authority_age_s` plus the time since the server received it. The server's
   * keep-alive repeats a silent robot's stored authority, and a parked robot
   * resends an identical one; only this age tells them apart. Absent from
   * older servers.
   */
  telemetry_age_s?: number;
  pose: Pose;
  goal: (Point & { yaw?: number }) | null;
}

/** Chassis polygon in the robot's base frame, x forward / y left. */
export type Footprint = [number, number][];

export interface Stamps {
  t_mono: number;
  t_wall: number;
  t_sess: number;
}

/**
 * One robot's view of frontier reservation arbitration. Leases are settled
 * between robots that share a frame: a verified component, or the surveyed
 * deployment frame when the scenario provides one; `frame` is null while the
 * robot's map authority is missing or stale.
 */
export interface ExplorationCoordination {
  frame: 'deployment' | 'component' | null;
  component_id: string | null;
  /** Robots whose intentions have been received in this mission. */
  peers_heard: string[];
  /** Live reservation targets held by peers, in the arbitration frame. */
  peer_leases: Record<string, [number, number, number]>;
  /** Peers whose current position is known and handed to the planner as a keep-out disc. */
  peer_bodies: string[];
  local: {
    target: [number, number, number];
    radius_m: number;
    decision: 'granted' | 'pending' | 'conflict' | 'expired' | 'unassigned';
    winner: string | null;
  } | null;
  last_decision: string;
  decisions: { granted: number; conflict: number; pending: number };
  /** Latest exploration state reported by each participant of the current run. */
  reports: Record<string, string>;
  completion: 'unknown' | 'incomplete' | 'complete';
}

/**
 * One inter-robot closure decision of one Swarm-SLAM solve
 * (`autonomy/cslam_closures.py`). `gnc_weight` is null when the gate refused
 * the closure, so GNC never weighed it; `status` classifies the final weight
 * for display and is independent of `adoption_status`.
 */
export interface ClosureRecord {
  id: string;
  /** [robot index, keyframe] endpoints. */
  from: [number, number];
  to: [number, number];
  /** [solver clock, optimizer robot index]. */
  solution_order: [number, number];
  gate_decision: string | null;
  gnc_weight: number | null;
  trusted_weight: number | null;
  status: 'accepted' | 'rejected_gnc' | 'rejected_gate' | 'unknown';
  adoption_status: 'adopted' | 'deferred' | 'unchanged' | 'rejected' | 'ignored';
  /** Joined two components: a fit, not independent verification. */
  first_link: boolean;
  sim_s: number | null;
}

export interface PadExclusion extends Point {
  drone_id: string;
  /** Already body-inflated centre-line reach, metres. */
  radius_m: number;
}

export interface RobotState extends Stamps {
  pad_exclusions?: PadExclusion[];
  type: 'robot_state';
  robot_id: string;
  robot_type: string;
  /** Adapter build and ROS distro, as declared at `hello`. */
  adapter?: string;
  ros?: string;
  /** Host the adapter dialled in from — observed on the socket, not configured. */
  peer?: string;
  pose: Pose;
  battery: number | null;
  mode: RobotMode;
  nav_status: NavStatus;
  /** True only after the adapter sees its navigation action servers. */
  navigation_ready?: boolean | null;
  /** Bounded native planner rejection, when the latest goal failed. */
  nav_failure_reason?: string | null;
  goal: Point | null;
  exploration_status?: "paused_teleop" | "idle" | "starting" | "exploring" | "waiting" | "locally_exhausted" | "complete" | "blocked" | "stopped";
  exploration_reason?: string | null;
  /** The waypoint being explored toward, while the planner can't route the robot there yet. */
  exploration_goal?: { x: number; y: number; z?: number } | null;
  peer_slam?: {
    robot_id: string;
    mission_id: string;
    keyframes: number;
    verified: number;
    rejected: number;
    by_peer: Record<string, number>;
    /** Latest closure decisions (at most 100); absent from older peers. */
    closures?: ClosureRecord[];
    /** Every decision this run recorded, archived ones included. */
    closure_total?: number;
  } | null;
  fleet_exploration_status?: "unknown" | "incomplete" | "complete";
  /** Frontier reservation arbitration as the robot's own coordinator sees it. */
  exploration_coordination?: ExplorationCoordination | null;
  flight?: FlightTelemetry | null;
  home_pose?: (Point & { yaw: number }) | null;
  planned_path: Point[];
  /** Global planner route, usually the full route to the goal. */
  global_planned_path?: Point[];
  /** Local controller trajectory currently selected for execution. */
  local_planned_path?: Point[];
  /**
   * The placement that moved this robot's navigation-frame pose, goal and
   * routes into the shared world frame; absent when it reports in that frame.
   * `z` is absent from older servers and then reads as 0.
   */
  navigation_transform?: Pose;
  /** The robot's current mapping authority; null while it has none or is offline. */
  live_mapping?: LiveMapping | null;
  capabilities: Capability[];
  unattended_s: number;
  online: boolean;
  /** Circumscribed chassis radius, metres, as declared by the adapter at `hello`. */
  footprint_radius?: number;
  /** Exact chassis polygon in base-frame metres, when the adapter provides it. */
  footprint?: Footprint | null;
  /** Robot-side Wi-Fi or mesh measurement, sampled with this pose. */
  network?: {
    interface: string;
    quality_pct: number;
    rssi_dbm: number;
    ssid?: string;
    bssid?: string;
    ping_ms?: number;
    connected_to_base?: boolean;
    hops?: number | null;
    rate_mbps?: number | null;
    reason?: string | null;
    source?: string;
  } | null;
  comms_recovery?: {
    state: string;
    remaining_s?: number | null;
  } | null;
}

export interface Detection {
  id: string;
  class: string;
  score: number;
  /**
   * Strongest score this entity has ever produced. The backend judges the
   * operator's floor against this rather than `score`, so a marker sitting
   * near its floor does not blink as the model's confidence wanders.
   */
  best_score: number;
  /**
   * Below the operator's floor for this robot and class. The backend only
   * sends these on the transition, so that raising a floor can retract
   * markers already on the map and lowering it can bring them back.
   */
  hidden?: boolean;
  robot_id: string;
  camera: string;
  bbox: [number, number, number, number] | null;
  /** Normalized segmentation outline, when the detector produced a mask. */
  polygon: [number, number][] | null;
  map_position: Point | null;
  first_seen: number;
  last_seen: number;
  observations: number;
}

/** One entry of the detector's class catalog, from `/api/detection/classes`. */
/** One located sighting kept as evidence behind an entity or a proposal. */
export interface DetectionSample {
  robot_id: string;
  x: number;
  y: number;
  score: number;
  t: number;
}

/** One contributing robot's local navigation-frame centroid for a reviewed object. */
export interface DetectionRobotPosition {
  x: number;
  y: number;
  count: number;
}

/** An object the operator confirmed onto the map. */
export interface DetectionEntity {
  id: string;
  class: string;
  /** Mean of every accepted observation, not the most recent frame. */
  position: Point;
  /** Per-robot local navigation-frame centroids for exact reprojection across views. */
  robot_positions?: Record<string, DetectionRobotPosition>;
  /** Distinct viewpoints folded into the centroid — the meaningful count. */
  observations: number;
  /** Every frame the object appeared in, including repeats from one pose. */
  sightings: number;
  best_score: number;
  robot_ids: string[];
  first_seen: number;
  last_seen: number;
  image?: string | null;
  samples: DetectionSample[];
}

/** A sighting waiting on accept / ignore / merge. */
export interface DetectionProposal {
  id: string;
  class: string;
  position: Point;
  /** Per-robot local navigation-frame centroids for exact reprojection across views. */
  robot_positions?: Record<string, DetectionRobotPosition>;
  observations: number;
  sightings: number;
  best_score: number;
  robot_ids: string[];
  first_seen: number;
  last_seen: number;
  image?: string | null;
  /** Set when an existing entity is close enough to be plausibly the same. */
  suggested_entity_id: string | null;
  suggested_distance: number | null;
}

export interface DetectionReview {
  entities: DetectionEntity[];
  proposals: DetectionProposal[];
  ignored: number;
  radii: { same: number; ask: number; ignore: number };
}

export interface DetectionClass {
  name: string;
  label: string;
  /** Catalog default score floor. Operators can raise it per class in settings. */
  min_score?: number;
}


/** Incremental robot-local Wi-Fi quality grid; 255 means no sample. */
export interface NetworkPatch {
  type: 'network_patch';
  robot_id: string;
  seq: number;
  resolution: number;
  origin: Point;
  width: number;
  height: number;
  x0: number;
  y0: number;
  w: number;
  h: number;
  /** base64(zlib(uint8[])) top-down, 0-100 quality / 255 no data */
  data: string;
}


export interface MapRegistration {
  score: number;
  overlap: number;
  /** Runner-up translation peak over the best, at the winning yaw. */
  ratio: number;
  /** Best rival at a different rotation over the best; catches symmetric aliases. */
  yaw_ratio: number;
  /** Fraction of the smaller map's known area shared with the reference. */
  support: number;
  confident: boolean;
  /** Whether this robot is contributing to the merged map right now. */
  accepted: boolean;
  /**
   * Consecutive ambiguous results since the last decisive one. Non-zero with
   * `accepted` still true means the merge is being held on an older transform.
   */
  misses: number;
  rejection: string | null;
  dyaw_deg: number;
  /** True once accepted, when the search refines instead of sweeping all rotations. */
  locked: boolean;
}

/** One robot's view of a collaborative pose graph (Swarm-SLAM / cslam). */
export interface SlamGraph {
  keyframes: number;
  /** True once the collaborative back end has placed this robot in the common frame. */
  in_common_frame: boolean;
  /** Optimiser residual, or null if the back end does not report one. */
  residual: number | null;
  /** Loop closures against each other robot — the thing that makes it swarm SLAM. */
  inter_robot: { other: string; count: number; last_t?: number }[];
  /**
   * This robot's SLAM frame expressed in the collaborative back end's common
   * frame. In `cslam` merge mode this REPLACES grid registration as the source
   * of the merge transform — it falls out of the loop closures rather than
   * being re-estimated from finished maps. `frame` names the cluster: robots
   * that have never met report different frames and must not be overlaid.
   */
  origin?: { x: number; y: number; yaw: number; frame?: string | null };
  t_mono?: number;
}

/**
 * How far independent grid correlation disagrees with the pose graph's
 * alignment. In `cslam` mode registration no longer produces the transform, so
 * what it reports is a cross-check drawn from evidence the loop closures did
 * not use. `confident: false` means the correlation could not separate rival
 * hypotheses — indicative, not a verdict.
 */
export interface CslamDisagreement {
  metres: number;
  degrees: number;
  confident: boolean;
}

export interface MapStatus {
  mode: 'static' | 'auto' | 'cslam';
  reference: string | null;
  // Raster transforms are response provenance, never status fallback data.
  registrations: Record<string, MapRegistration>;
  global_members: string[];
  view_by_robot: Record<string, 'global' | 'local'>;
  slam_graphs?: Record<string, SlamGraph>;
  cslam_disagreement?: Record<string, CslamDisagreement>;
}

/** Merge knobs the Swarm SLAM panel can change without a restart. */
export interface SlamOperatorSettings {
  registration_mode?: string;
  allow_inter_robot: boolean;
  min_support: number;
  min_inter_robot_connections: number;
  min_inter_robot_separation_m: number;
  max_contiguous_gap_s: number;
  min_temporal_registration_score: number;
  odom_hint_weight: number;
}

export interface SlamBackendStatus {
  keyframes?: number;
  queued?: number;
  dropped?: number;
  ingested?: number;
  dirty?: boolean;
  last_error?: string;
  has_snapshot?: boolean;
  components?: { id: number; robots: string[] }[];
  accepted_closures?: number;
  inter_robot_closures?: number;
}

/**
 * What an operator may decide about a robot. Deliberately short: the adapter
 * declares what it is and where it came from at `hello`, so anything the robot
 * can report is read from the robot rather than typed in here.
 */
export interface RobotConnectionSettings {
  id: string;
  enabled: boolean;
  color?: string;
}

export type DriveControlMode = 'arrows' | 'joystick';

export interface AppSettings {
  unattended_threshold_s: number;
  /** After clearing an alert, same id stays suppressed for this many seconds. */
  alert_suppress_s: number;
  robot_count: number;
  /**
   * What the manual-drive control looks like: a four-button direction pad or an
   * analogue thumbstick. Keyboard WASD/arrow keys drive in either mode, so this
   * only chooses the on-screen control.
   */
  drive_control_mode: DriveControlMode;
  detection_enabled: boolean;
  detection_sensitivity: number;
  /** Catalog class names the detector should look for. */
  detection_classes: string[];
  /**
   * Fleet-wide per-class minimum model score, defaulting to each class's
   * catalog floor. Enforced by the backend against stored detections, so a
   * change here applies immediately and retroactively rather than waiting for
   * the robots to notice.
   */
  detection_class_floors: Record<string, number>;
  /**
   * Review radii, metres. Inside `same` a sighting is folded into the object
   * already on the map without asking; between the two it is the ambiguous
   * case and the operator is offered the merge.
   */
  detection_same_radius_m: number;
  detection_ask_radius_m: number;
  /**
   * Sparse per-robot overrides of the above, keyed by robot id then class.
   * A robot with no entry follows the fleet value, including later changes
   * to it — so only classes an operator actually moved are stored.
   */
  detection_robot_floors: Record<string, Record<string, number>>;
  /**
   * Derived by the backend, never set here: the lowest floor any robot needs,
   * which is what the detectors actually capture at. Read-only for the UI.
   */
  detection_capture_floors: Record<string, number>;
  /** Unify all detections under a single name and color in the frontend. */
  detection_single_mode?: boolean;
  detection_single_name?: string;
  detection_single_color?: string;
  detection_cross_class_merge?: boolean;
  /** Debug override: bypass simulated multi-hop mesh limits and ground-station disconnects. */
  comms_perfect_debug?: boolean;
  /** Seconds a robot keeps exploring after losing ground-station link before returning to last link point. */
  comms_disconnect_explore_s?: number;
  /** Seconds a robot waits at the last connected point before heading home until reconnected. */
  comms_reconnect_wait_s?: number;
  robots: RobotConnectionSettings[];
}

export interface Alert {
  id: string;
  level: AlertLevel;
  kind: 'unattended' | 'nav_failure' | 'adapter_disconnect' | 'stream_loss' | 'fault';
  robot_id: string | null;
  message: string;
  /** The raw reason behind `message`, e.g. the planner's own words. */
  detail?: string | null;
  t_wall: number;
  acknowledged: boolean;
}

export interface SessionState {
  type: 'session_state';
  running: boolean;
  name: string | null;
  started_at: number | null;
  elapsed_s: number;
  recording: boolean;
}

/**
 * Progress of a simulation reset, broadcast to every client rather than returned
 * to the one that asked — a reset changes what everyone is looking at.
 *
 * `phase: 'done'` distinguishes three ways a robot can fail to reset, because
 * they need different responses: `unreachable` never got the command,
 * `no_response` got it and went quiet, and `partial` answered with the steps
 * that failed. Any robot in `failed` will push its old map back within seconds.
 */
export interface SimReset {
  type: 'sim_reset';
  phase: 'start' | 'done';
  skipped: string[];
  /** Robots the reset was addressed to. Present on `start`. */
  robots?: string[];
  ok?: boolean;
  reset?: string[];
  unreachable?: string[];
  no_response?: string[];
  partial?: Record<string, Record<string, boolean>>;
  failed?: string[];
  timed_out?: boolean;
  request_id?: string;
  error?: string;
}

export interface SimResetSupervisorStatus {
  version: 1;
  supervisor_available?: boolean;
  request_id?: string;
  phase: 'idle' | 'accepted' | 'stopping' | 'starting' | 'verifying' | 'done' | 'failed' | 'legacy';
  ok: boolean | null;
  error?: string;
}

/* ---------- server → GUI ---------- */

export type CommandResult = {
  type: 'command_result'; command_id: string; robot_id: string; command: string;
  request_id?: string | null;
  outcome: 'accepted' | 'sent' | 'refused' | 'not_delivered'; reason: string;
};

export type ServerMessage =
  | CommandResult
  | RobotState
  | NetworkPatch
  | { type: 'network_clear'; robot_id: string | null }
  | { type: 'robot_map_reset'; robot_id: string; mission_id: string; map_epoch: number }
  | SessionState
  | { type: 'fleet_change'; robots: RobotState[] }
  | { type: 'detection'; detection: Detection }
  | { type: 'alert'; alert: Alert }
  | { type: 'alert_clear'; id: string }
  | { type: 'settings_state'; settings: AppSettings }
  | ({ type: 'detection_review' } & DetectionReview)
  | SimReset;

/* ---------- GUI → server ---------- */

export type ClientMessage =
  | { type: 'cancel_goal'; robot_id: string }
  | { type: 'return_home'; robot_id: string }
  | { type: 'drive'; robot_id: string; payload: { linear: number; angular: number; vertical?: number } }
  | { type: 'select_robots'; robot_ids: string[] }
  | { type: 'switch_camera'; robot_id: string }
  | { type: 'arm_camera_goal'; robot_id: string; armed: boolean }
  | { type: 'acknowledge_alert'; id: string }
  | { type: 'report_target'; robot_id: string; payload: Point }
  | { type: 'stop_all' }
  | { type: 'start_explore' | 'stop_explore'; robot_id: string }
  | { type: 'reset_sim' }
  | { type: 'body_command'; robot_id: string; action: string; height?: number }
  | { type: 'flight_command'; robot_id: string; action: 'takeoff' | 'land' | 'resume_scouting' }
  | { type: 'detection_accept'; proposal_id: string }
  | { type: 'detection_ignore'; proposal_id: string }
  | { type: 'detection_merge'; proposal_id: string; entity_id: string }
  | { type: 'detection_forget'; entity_id?: string; proposal_id?: string }
  | { type: 'detection_forget_all'; include_proposals?: boolean }
  | { type: 'detection_clear_proposals' }
  | { type: 'detection_delete_all' }
  | { type: 'detection_unignore' }
  | { type: 'discard_robot'; robot_id: string };

export type ClientAction = ClientMessage['type'];

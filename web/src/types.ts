/**
 * ER-Sim Lab — shared API / scene types.
 * Mirrors docs/API_CONTRACT.md (v1, browser Y-up coordinate system).
 * Quaternions are always MuJoCo order [w, x, y, z].
 */

export type Vec3 = [number, number, number];
export type QuatWXYZ = [number, number, number, number];
export type Pose7 = [number, number, number, number, number, number, number];

export type ScenarioId = 'home' | 'warehouse' | 'arena' | (string & {});

export interface ScenarioFeatures {
  wave?: boolean;
  lunge?: boolean;
  gravity_probe?: boolean;
  [key: string]: boolean | undefined;
}

export interface ScenarioSummary {
  id: ScenarioId;
  index?: string;
  title: string;
  subtitle?: string;
  kicker?: string;
  description?: string;
  primary_robot?: string;
  robot_ids?: string[];
  features?: ScenarioFeatures;
}

export interface ApiMeta {
  project?: string;
  phase?: string;
  physics?: string;
  scenarios?: string[];
  attribution?: string;
}

export interface ScenarioCatalog {
  scenarios: ScenarioSummary[];
}

export interface PhysicsSpec {
  engine?: string;
  version?: string;
  timestep?: number;
  substeps?: number;
  rate_hz?: number;
}

export interface ControlSpec {
  id: string;
  label?: string;
  joint?: string;
  min?: number;
  max?: number;
  default?: number;
  unit?: string;
}

export interface GeomSpec {
  mesh_url: string;
  pos?: Vec3;
  quat?: QuatWXYZ;
  /** Already converted to browser axes by the backend. */
  scale?: Vec3;
  rgba?: [number, number, number, number];
  name?: string;
}

export interface BodySpec {
  name: string;
  geoms: GeomSpec[];
}

export interface RobotVisual {
  /** Robot STL vertex data is still MuJoCo z-up; rotateX(-90deg) once on load. */
  mesh_axes?: 'mujoco_z_up' | 'y_up' | string;
  mesh_transform?: string;
  bodies: BodySpec[];
}

export interface RobotSpec {
  id: string;
  display_name?: string;
  license?: string;
  license_url?: string;
  prefix?: string;
  joint_count?: number;
  actuator_count?: number;
  mass_kg?: number;
  visual: RobotVisual;
  controls?: ControlSpec[];
}

export interface FloorSpec {
  size?: [number, number];
  color?: string;
  grid_color?: string;
  grid_opacity?: number;
}

export interface EnvItemSpec {
  instance_id: string;
  asset_id?: string;
  label?: string;
  gltf_url: string;
  position?: Vec3;
  /** degrees around browser +Y */
  rotation_y?: number;
  scale?: number | Vec3;
  normalize?: 'ground_center' | string;
  cast_shadow?: boolean;
}

export interface EnvironmentSpec {
  hdri_url?: string;
  background?: string;
  background_blur?: number;
  environment_intensity?: number;
  floor?: FloorSpec;
  items?: EnvItemSpec[];
  /** Some backend revisions nest auxiliary here; top-level is also accepted. */
  auxiliary?: AuxiliarySpec[];
}

export interface PropSpec {
  id: string;
  kind?: 'sphere' | 'box' | string;
  label?: string;
  radius?: number;
  color?: string;
  emissive?: string;
  emissive_intensity?: number;
  /** Full box extents [x, y, z] in metres, centred on the rigid-body origin. */
  size?: Vec3;
  gltf_url?: string;
  origin_offset?: Vec3;
  normalize?: string;
  scale?: number;
  roughness?: number;
  metalness?: number;
  [key: string]: unknown;
}

export interface AuxiliarySpec {
  instance_id: string;
  kind?: 'pallet' | string;
  label?: string;
  position?: Vec3;
  rotation_y?: number;
  size?: Vec3;
  color?: string;
  [key: string]: unknown;
}

export interface CameraSpec {
  id: string;
  label?: string;
  position: Vec3;
  target?: Vec3;
  fov?: number;
}

export interface ScenarioManifest extends ScenarioSummary {
  coordinate_system?: string;
  physics?: PhysicsSpec;
  robots: RobotSpec[];
  environment?: EnvironmentSpec;
  props?: PropSpec[];
  auxiliary?: AuxiliarySpec[];
  cameras?: CameraSpec[];
  attribution?: string[];
}

export interface RobotState {
  bodies?: Record<string, number[]>;
}

export interface ContactPair {
  a?: string;
  b?: string;
  point?: Vec3;
}

export interface ContactState {
  count?: number;
  robot_robot?: number;
  pairs?: ContactPair[];
}

export interface TelemetryState {
  fps?: number;
  steps?: number;
  root_height?: number;
  probe_height?: number;
  robot_heights?: Record<string, number>;
  gravity?: number;
  cup_height?: number;
  grasp_phase?: string;
  fixed_base?: boolean;
}

export interface TaskEvent {
  phase: string;
  t_sim?: number;
  t_task?: number;
  cup_z?: number;
  cup_xy?: number[];
  adapter_contacts?: number;
  cup_supported?: boolean;
  [key: string]: unknown;
}

export interface TaskState {
  phase: string;
  active: boolean;
  done: boolean;
  success: boolean;
  failed: boolean;
  fail_reason: string | null;
  trial_id: number | null;
  fault: string | null;
  flags: { perception?: boolean; grasp: boolean; lift: boolean; transport: boolean; place: boolean };
  task_time_s: number;
  phase_elapsed_s: number;
  cup_height: number;
  cup_xy_error_mm: number;
  adapter_gap: number;
  adapter_contacts: number;
  cup_resting_contacts: string[];
  grasp_contacts: number;
  target_xy?: number[];
  events?: TaskEvent[];
  metrics?: Record<string, unknown>;
  trial_serial?: number;
  history?: Array<Record<string, unknown>>;
  contact_state?: string;
  slip_events?: number;
  drop_events?: number;
  recovered?: boolean;
  recovery?: RecoveryState | null;
}

export interface RecoveryState {
  attempt?: number; kind?: string; original_failure?: string; classification?: string; fault?: string | null;
  executed?: string[]; steps?: string[]; success?: boolean | null; failure_reason?: string | null;
  reobserved_cup?: number[] | null; place_correction_mm?: number[] | null; started_s?: number; ended_s?: number;
  [key: string]: unknown;
}

export interface P2Snapshot {
  cup_type?: string;
  cup_label?: string;
  handle_applicable?: boolean;
  handle_dir_requested_deg?: number | null;
  p3_1?: {
    ik_precheck_ok?: boolean | null;
    ik_precheck_attempts?: number;
    fallback_used?: boolean | null;
    fallback_label?: string | null;
    ik_alt_realigned_yaw?: boolean | null;
    ik_unreachable?: boolean | null;
    handle_outside_design?: boolean | null;
    safe_state_ok?: boolean | null;
    control_stable?: boolean | null;
    reachability_ok?: boolean | null;
    recovery_flow?: string | null;
    grip_drift_max_mm?: number;
    grip_stability_tighten?: number;
    place_verify_tol_mm?: number | null;
    place_accept_mm?: number | null;
    place_accept_used?: boolean | null;
    numeric_guard_triggered?: boolean | null;
    cup_inhand_xy_err_mm?: number | null;
    cup_xy_err_mm_final?: number | null;
    cup_supported?: boolean | null;
    cup_on_target_pad?: boolean | null;
    cup_speed_final?: number | null;
    cup_resting_contacts?: string[];
  } | null;
  recovery_state?: RecoveryState | null;
  perception?: {
    ok: boolean;
    cup?: { x: number; y: number; z_center: number; z_top?: number; yaw_deg?: number | null; handle_angle_deg?: number | null; yaw_applicable?: boolean; handles_visible?: boolean; handle_confidence?: number; confidence: number; pixels?: number; handle_pixels?: number } | null;
    target?: { x: number; y: number; z_top?: number; confidence: number; pixels?: number } | null;
    obstacle?: { x: number; y: number; z_top: number; confidence: number } | null;
    table?: { z_est: number | null; ok: boolean };
    errors?: string[];
    timing_ms?: Record<string, number>;
    eval?: Record<string, number | null>;
    image_rgb?: string;
    image_overlay?: string;
    reestimate?: Record<string, unknown> | null;
    verify?: Record<string, unknown> | null;
    recovery?: Record<string, unknown> | null;
    cup_inhand?: { x: number; y: number; z_center?: number; pixels?: number; confidence?: number; distance_from_hint_mm?: number } | null;
  } | null;
  debug?: boolean;
  gt_debug?: { cup?: { x: number; y: number; z: number; yaw_deg: number }; target?: { x: number; y: number }; obstacle?: { x: number; y: number; top_z: number } } | null;
  control?: { target?: number[] | null; actual?: number[]; cup?: number[]; pos_err_mm?: number | null; rot_err_deg?: number | null; max_pos_err_mm?: number; mean_pos_err_mm?: number; max_rot_err_deg?: number; max_joint_step_rad?: number; max_joint_speed?: number; joint_limit_hits?: number;
  yaw_cmd_deg?: number | null; yaw_actual_deg?: number | null; yaw_err_deg?: number | null; yaw_response_deg?: number | null;
  place_accept_used?: boolean | null; place_verify_tol_mm?: number | null; place_accept_mm?: number | null;
  cup_inhand_xy_err_mm?: number | null; cup_xy_err_mm_final?: number | null;
    inhand_used?: boolean; inhand_offset_mm?: number[] | null; place_error_verify_mm?: number | null; place_adjustments?: number; cup_inhand?: { x: number; y: number; z_center?: number } | null };
  contact?: { state?: string; count?: number; force_sum_N?: number; force_max_N?: number; slip_events?: number; drop_events?: number; handle_contacts?: number; blocker_contacts?: number; collision_count?: number; contact_abnormal_count?: number; grip_drift_max_mm?: number; grip_stability_tighten?: number; contact_states?: Array<{ t: number; state: string; phase: string; n: number; force: number }> };
  reset?: { settle_s?: number; stable?: boolean; hold_s?: number; arm_vel_tol?: number; adapter_speed_tol?: number; cup_speed_tol?: number; final_arm_vel?: number; final_cup_speed?: number };
  target?: { x: number; y: number; id?: string };
  target_pose_browser?: number[];
  observation_seq?: number;
  plan?: { ik_ok?: boolean; ik_msg?: string; yaw_deg_est?: number | null; obstacle_near?: boolean; obstacle_clearance?: number; lift_z?: number; yaw_cmd_deg?: number; handle_dir_deg?: number | null; inhand_used?: boolean; inhand_offset?: number[] | null; place_arm?: number[]; jaw_close?: number; fallback_used?: boolean; fallback_label?: string | null; ik_unreachable?: boolean; ik_min_joint_margin_rad?: number; ik_precheck_attempts?: number } | null;
}

export interface SimState {
  type: 'state';
  scenario?: string;
  seq?: number;
  sim_time?: number;
  paused?: boolean;
  mode?: 'idle' | 'wave' | 'lunge' | string;
  robots?: Record<string, RobotState>;
  props?: Record<string, number[]>;
  controls?: Record<string, number>;
  targets?: Record<string, number>;
  contacts?: ContactState;
  telemetry?: TelemetryState;
  task?: TaskState | null;
  p2?: P2Snapshot | null;
  p3?: P2Snapshot | null;
  p4?: Record<string, any> | null;
  p5?: Record<string, any> | null;
  target_pose?: number[];
}

export interface CommandAck {
  type: 'ack';
  action?: string;
  ok?: boolean;
  id?: string;
  value?: number;
}

export interface ServerError {
  type: 'error';
  message?: string;
}

export type ServerMessage = SimState | CommandAck | ServerError | { type: string; [key: string]: unknown };

export type SetControlCommand = {
  type: 'command';
  action: 'set_control';
  id: string;
  value: number;
};

export type SimpleCommandAction =
  | 'wave'
  | 'reset'
  | 'pause'
  | 'resume'
  | 'lunge'
  | 'start_task'
  | 'abort_task'
  | 'step'
  | 'gripper_open'
  | 'gripper_close'
  | 'gripper_test'
  | 'select_target'
  | 'set_debug';

export type SimCommand = SetControlCommand | { type: 'command'; action: SimpleCommandAction; [key: string]: unknown };

export type LinkStatus = 'connecting' | 'live' | 'reconnecting';

export type AssetPhase = 'idle' | 'loading' | 'ready' | 'error';

export interface LoadProgress {
  scenario: string;
  hdri: AssetPhase;
  robotsDone: number;
  robotTotal: number;
  robotFailed: number;
  envDone: number;
  envTotal: number;
  envFailed: number;
  propsReady: number;
  propsTotal: number;
  propsDone: number;
  auxiliaryBuilt: number;
  robotGroups: number;
  robotGeoms: number;
  envObjects: number;
  propObjects: number;
  meshCount: number;
  finalized: boolean;
}

export interface AckInfo {
  action: string;
  ok: boolean;
  at: number;
}

export interface SceneEventHandlers {
  onProgress: (progress: LoadProgress) => void;
  onError: (message: string) => void;
  onContextLost: (lost: boolean) => void;
  onCameraOrbit?: () => void;
}

/** Read-only verification hook, see docs/API_CONTRACT.md § Frontend debug hook. */
export interface ErsimDebug {
  readonly ready: boolean;
  readonly scenario: string;
  readonly connected: boolean;
  readonly stateCount: number;
  readonly simTime: number;
  readonly state: SimState | null;
  readonly meshCount: number;
  readonly cameraPreset: string;
  readonly lastError: string | null;
  // Additional observability fields (not part of the required minimum).
  readonly linkStatus: LinkStatus;
  readonly reconnectAttempt: number;
  readonly wsRate: number;
  readonly envAssetsReady: number;
  readonly envAssetsTotal: number;
  readonly robotMeshesReady: number;
  readonly robotMeshesTotal: number;
  readonly propsReady: number;
  readonly propsTotal: number;
  readonly auxiliaryCount: number;
  readonly lastAck: AckInfo | null;
  readonly lastErrorSource: 'asset' | 'link' | 'server' | 'runtime' | null;
}

declare global {
  interface Window {
    __ERSIM__?: ErsimDebug;
  }
}

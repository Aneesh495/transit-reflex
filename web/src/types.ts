export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface Aabb3 {
  min: Vec3;
  max: Vec3;
}

export interface Obstacle {
  id: number;
  kind:
    | "LowHurdle"
    | "HighGantry"
    | "FullPillar"
    | "ForkDivider"
    | "ExpressTram"
    | "FreightCar"
    | "SweepDrone";
  lane: number;
  bounds: Aabb3;
  velocity: Vec3;
  active: boolean;
  pattern_tag: number;
}

export interface SurfaceSegment {
  id: number;
  kind: "Ramp" | "ElevatedDeck" | "DeckGap";
  lane: number;
  z_start: number;
  z_end: number;
  y_start: number;
  y_end: number;
  gap_floor_y: number;
}

export interface OneWayFork {
  id: number;
  z_start: number;
  z_end: number;
  seam: number;
  allowed_dir: number;
}

export interface FluxCoin {
  id: number;
  lane: number;
  pos: Vec3;
  radius: number;
  value: number;
  collected: boolean;
  placement: string;
}

export interface RunnerPose {
  stride_phase_rad: number;
  torso_pitch_rad: number;
  bank_roll_rad: number;
  crouch_scale_y: number;
  thruster_intensity: number;
}

export interface ThemeLightingProfile {
  theme: string;
  sky_top_rgb: [number, number, number];
  sky_horizon_rgb: [number, number, number];
  viaduct_rgb: [number, number, number];
  rail_glow_rgb: [number, number, number];
  sun_dir: Vec3;
  fog_density: number;
}

export interface PlannerDecision {
  action: string;
  mode: string;
  safe_action_slack_secs: number;
  min_clearance_m: number;
  reachable_lanes_mask: number;
  predicted_trajectory: Vec3[];
  expected_coins: number;
  coin_conflict_detected: boolean;
  used_fallback: boolean;
}

export interface PixelDetection {
  lane: number;
  estimated_kind: string;
  estimated_distance_m: number;
  estimated_rel_speed: number;
  class_confidence: number;
  occlusion_confidence: number;
}

export interface PixelObsSummary {
  tick: number;
  detections: PixelDetection[];
  min_confidence: number;
  fallback_triggered: boolean;
  fallback_reason: string | null;
}

export interface SessionLifecycleCounters {
  pauses: number;
  resumes: number;
  disconnects: number;
  restarts: number;
  restores: number;
  deaths: number;
  revives_attempted: number;
}

export interface CrashInfo {
  tick: number;
  reason: string;
  obstacle_id: number | null;
  toi: number;
  player_pos: Vec3;
  normal: Vec3;
}

export interface BroadcastFrame {
  tick: number;
  real_elapsed_secs: number;
  sim_duration_secs: number;
  speed_ratio: number;
  fps_measured: number;
  seed: number;
  stratum: string;
  theme: string;
  lighting: ThemeLightingProfile;
  agent_enabled: boolean;
  policy_mode: string;
  paused: boolean;
  alive: boolean;
  crash: CrashInfo | null;
  player_pos: Vec3;
  player_vel: Vec3;
  current_lane: number;
  target_lane: number;
  posture: string;
  runner_pose: RunnerPose;
  distance_m: number;
  coins_collected: number;
  reachable_coin_opportunities: number;
  collection_opportunity_fraction: number;
  near_misses: number;
  survival_ticks: number;
  applied_action: string;
  pending_actions: string[];
  counters: SessionLifecycleCounters;
  decision: PlannerDecision | null;
  pixel_summary: PixelObsSummary | null;
  obstacles: Obstacle[];
  surfaces: SurfaceSegment[];
  forks: OneWayFork[];
  coins: FluxCoin[];
  state_hash: string;
}

export interface ReviewFrame {
  tick: number;
  sim_secs: number;
  player_pos: Vec3;
  player_vel: Vec3;
  current_lane: number;
  target_lane: number;
  posture: string;
  applied_action: string;
  min_obstacle_clearance_m: number;
  coins_collected: number;
  near_misses: number;
  alive: boolean;
  state_hash: string;
}

export interface RouteComparisonReport {
  seed: number;
  chunks: number;
  collect_survived: boolean;
  avoid_survived: boolean;
  collect_coins: number;
  avoid_coins: number;
  collect_min_slack_secs: number;
  avoid_min_slack_secs: number;
  divergence_ticks: number[];
  avoid_conflicts_detected: number;
}

export interface PixelPreviewResponse {
  tick: number;
  width: number;
  height: number;
  theme: string;
  rgb_base64: string;
  summary: PixelObsSummary | null;
}

use serde::{Deserialize, Serialize};
use tr_math::{Aabb3, Box3Interval, Interval, Vec3};
use tr_world::{
    Action, Lane, Obstacle, PlayerState, Posture, SurfaceKind, SurfaceSegment, WorldConfig,
    CORRIDOR_HALF_WIDTH, LANE_WIDTH,
};

/// Bitmask of possible discrete runner postures within an abstract state box.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PostureMask(pub u8);

impl PostureMask {
    pub const STANDING: u8 = 1 << 0;
    pub const AIRBORNE: u8 = 1 << 1;
    pub const ROLLING: u8 = 1 << 2;
    pub const ALL: Self = Self(Self::STANDING | Self::AIRBORNE | Self::ROLLING);

    #[inline]
    pub fn from_posture(p: Posture) -> Self {
        match p {
            Posture::Standing => Self(Self::STANDING),
            Posture::Airborne => Self(Self::AIRBORNE),
            Posture::Rolling => Self(Self::ROLLING),
        }
    }

    #[inline]
    pub fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    /// Maximum capsule height over all postures enabled in the mask.
    #[inline]
    pub fn max_height(self, config: &WorldConfig) -> f64 {
        if (self.0 & (Self::STANDING | Self::AIRBORNE)) != 0 {
            config.standing_height
        } else {
            config.rolling_height
        }
    }

    /// Minimum capsule height over all postures enabled in the mask.
    #[inline]
    pub fn min_height(self, config: &WorldConfig) -> f64 {
        if (self.0 & Self::ROLLING) != 0 {
            config.rolling_height
        } else {
            config.standing_height
        }
    }
}

/// Discrete interval abstraction enclosing a set of continuous runner states.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AbstractState {
    pub x: Interval,
    pub y: Interval,
    pub z: Interval,
    pub vy: Interval,
    pub vz: Interval,
    pub lane_min: Lane,
    pub lane_max: Lane,
    pub target_lane_min: Lane,
    pub target_lane_max: Lane,
    pub postures: PostureMask,
    pub grounded_possible: bool,
    pub airborne_possible: bool,
    pub roll_rem_min: u16,
    pub roll_rem_max: u16,
}

impl AbstractState {
    /// Constructs a tight abstract interval box enclosing a concrete `PlayerState`.
    pub fn from_player(p: &PlayerState, xy_uncert: f64, z_uncert: f64) -> Self {
        Self {
            x: Interval::from_center_radius(p.pos.x, xy_uncert),
            y: Interval::from_center_radius(p.pos.y, xy_uncert),
            z: Interval::from_center_radius(p.pos.z, z_uncert),
            vy: Interval::from_center_radius(p.vel.y, 0.05),
            vz: Interval::from_center_radius(p.vel.z, 0.05),
            lane_min: p.current_lane,
            lane_max: p.current_lane,
            target_lane_min: p.target_lane,
            target_lane_max: p.target_lane,
            postures: PostureMask::from_posture(p.posture),
            grounded_possible: p.grounded,
            airborne_possible: !p.grounded,
            roll_rem_min: p.roll_ticks_rem,
            roll_rem_max: p.roll_ticks_rem,
        }
    }

    /// Checks whether a concrete `PlayerState` lies inside this abstract box.
    pub fn contains_player(&self, p: &PlayerState) -> bool {
        self.x.contains(p.pos.x)
            && self.y.contains(p.pos.y)
            && self.z.contains(p.pos.z)
            && self.vy.contains(p.vel.y)
            && self.vz.contains(p.vel.z)
            && (self.postures.0 & PostureMask::from_posture(p.posture).0) != 0
    }
}

/// Result of a conservative abstract safety check over a one-step transition.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AbstractSafetyResult {
    pub safe: bool,
    pub min_abstract_clearance: f64,
    pub swept_envelope: Box3Interval,
    pub violated_obstacle_ids: Vec<u64>,
}

/// Propagates an abstract state interval conservatively over one fixed step `dt`.
pub fn step_abstract(
    s0: &AbstractState,
    action: Action,
    config: &WorldConfig,
    surfaces: &[SurfaceSegment],
    obstacles: &[Obstacle],
) -> AbstractState {
    let dt = config.dt_secs;

    // Conservative lateral displacement bound per tick: max cosine slope during switch (including mid-switch reversal up to 2 lanes).
    let max_lat_step = (std::f64::consts::FRAC_PI_2 * 2.0 * LANE_WIDTH)
        / (config.lane_switch_ticks as f64);

    let (next_target_min, next_target_max) = match action {
        Action::LaneLeft => (
            s0.target_lane_min.shift(-1).unwrap_or(Lane::LEFT),
            s0.target_lane_max,
        ),
        Action::LaneRight => (
            s0.target_lane_min,
            s0.target_lane_max.shift(1).unwrap_or(Lane::RIGHT),
        ),
        _ => (s0.target_lane_min, s0.target_lane_max),
    };

    let x_reach_min = next_target_min.x_center().min(s0.x.min);
    let x_reach_max = next_target_max.x_center().max(s0.x.max);
    let next_x = Interval::new(
        (s0.x.min - max_lat_step).max(x_reach_min).max(-CORRIDOR_HALF_WIDTH),
        (s0.x.max + max_lat_step).min(x_reach_max).min(CORRIDOR_HALF_WIDTH),
    )
    .inflate(1e-6);

    // Longitudinal velocity stays bounded within `[v_fwd_min, v_fwd_max]`.
    let next_vz = Interval::new(
        s0.vz.min.max(config.v_fwd_min),
        (s0.vz.max + config.accel_per_sec * dt).min(config.v_fwd_max),
    );
    let dz = next_vz.scale(dt);
    let next_z = s0.z.add(dz);

    // Vertical velocity interval across Jump, Roll fast-fall, and gravity.
    let mut vy_entry = s0.vy;
    let mut postures = s0.postures;
    let mut roll_min = s0.roll_rem_min;
    let mut roll_max = s0.roll_rem_max;

    match action {
        Action::Jump => {
            if s0.grounded_possible {
                vy_entry = vy_entry.hull(Interval::point(config.jump_velocity));
                postures = postures.union(PostureMask(PostureMask::AIRBORNE));
                roll_min = 0;
            }
        }
        Action::Roll => {
            if s0.airborne_possible {
                vy_entry = vy_entry.hull(Interval::new(
                    vy_entry.min.min(config.fast_fall_velocity),
                    vy_entry.max,
                ));
            }
            if s0.grounded_possible {
                postures = postures.union(PostureMask(PostureMask::ROLLING));
                roll_max = roll_max.max(config.roll_duration_ticks);
            }
        }
        Action::None | Action::LaneLeft | Action::LaneRight => {}
    }

    // If roll could expire during this tick, conservatively include Standing height!
    if s0.roll_rem_min <= 1 {
        postures = postures.union(PostureMask(PostureMask::STANDING));
    }

    let g_dt = config.gravity * dt;
    let half_g_dt2 = 0.5 * config.gravity * dt * dt;
    let dy = vy_entry.scale(dt).add(Interval::point(half_g_dt2));
    let mut next_y = s0.y.add(dy);
    let mut next_vy = vy_entry.add(Interval::point(g_dt));

    // Bound floor elevation across intersecting ramps, elevated decks, gaps, and walkable tram roofs.
    let mut floor_min = 0.0_f64;
    let mut floor_max = 0.0_f64;
    for seg in surfaces {
        let seg_z = Interval::new(seg.z_start, seg.z_end);
        if seg_z.overlaps(next_z) {
            let seg_x = Interval::from_center_radius(seg.lane.x_center(), tr_world::LANE_WIDTH * 0.5);
            if seg_x.overlaps(next_x) {
                match seg.kind {
                    tr_world::SurfaceKind::DeckGap => {
                        floor_min = floor_min.min(seg.gap_floor_y);
                    }
                    tr_world::SurfaceKind::Ramp | tr_world::SurfaceKind::ElevatedDeck => {
                        let y_lo = seg.y_start.min(seg.y_end);
                        let y_hi = seg.y_start.max(seg.y_end);
                        floor_min = floor_min.min(y_lo);
                        if s0.y.max + config.max_step_up >= y_lo {
                            floor_max = floor_max.max(y_hi);
                        }
                    }
                }
            }
        }
    }
    for obs in obstacles {
        if obs.active && obs.kind.has_walkable_roof() {
            let ob_z = Interval::new(obs.bounds.min.z - 0.2, obs.bounds.max.z + 0.2);
            let ob_x = Interval::new(obs.bounds.min.x - 0.2, obs.bounds.max.x + 0.2);
            if ob_z.overlaps(next_z) && ob_x.overlaps(next_x) && s0.y.max + config.max_step_up >= obs.bounds.max.y {
                floor_max = floor_max.max(obs.bounds.max.y);
            }
        }
    }

    if next_y.min < floor_min {
        next_y.min = floor_min;
        next_y.max = next_y.max.max(floor_min);
        next_vy = next_vy.hull(Interval::point(0.0));
    }
    if next_y.min <= floor_max && next_y.max >= floor_min {
        next_y = next_y.hull(Interval::point(floor_min));
        next_vy = next_vy.hull(Interval::point(0.0));
    }

    let grounded_possible = next_y.min <= floor_max + 1e-4;
    let airborne_possible = next_y.max > floor_min + 1e-4;
    if airborne_possible {
        postures = postures.union(PostureMask(PostureMask::AIRBORNE));
    }
    if grounded_possible {
        postures = postures.union(PostureMask(PostureMask::STANDING));
    }

    AbstractState {
        x: next_x,
        y: next_y,
        z: next_z,
        vy: next_vy,
        vz: next_vz,
        lane_min: next_target_min,
        lane_max: next_target_max,
        target_lane_min: next_target_min,
        target_lane_max: next_target_max,
        postures,
        grounded_possible,
        airborne_possible,
        roll_rem_min: roll_min.saturating_sub(1),
        roll_rem_max: roll_max.saturating_sub(1),
    }
}

/// Evaluates conservative swept collision safety between `[s0, s1]`, obstacles, and surface hazards over `dt`.
pub fn check_abstract_step_safety(
    s0: &AbstractState,
    s1: &AbstractState,
    obstacles: &[Obstacle],
    surfaces: &[SurfaceSegment],
    config: &WorldConfig,
) -> AbstractSafetyResult {
    let h_max = s0.postures.union(s1.postures).max_height(config);
    let x_hull = s0.x.hull(s1.x);
    let y_hull = s0.y.hull(s1.y);
    let z_hull = s0.z.hull(s1.z);

    let swept_envelope = Box3Interval::from_swept_capsule(
        x_hull.min,
        x_hull.max,
        y_hull.min,
        y_hull.max,
        z_hull.min,
        z_hull.max,
        config.capsule_radius + 1e-6,
        h_max + 1e-6,
    );

    let mut min_clr = f64::INFINITY;
    let mut violated = Vec::new();
    let dt = config.dt_secs;

    for obs in obstacles {
        if !obs.active {
            continue;
        }
        let obs_box = obs.bounds.swept_hull_interval(obs.velocity * dt);
        let sep = swept_envelope.separation(obs_box);
        min_clr = min_clr.min(sep);
        if swept_envelope.overlaps(obs_box) {
            violated.push(obs.id);
        }
    }

    // Check deck gap fall and ramp front-wall impact conservatively.
    if s1.y.min <= -1.2 {
        min_clr = 0.0;
        violated.push(u64::MAX - 1);
    }
    for seg in surfaces {
        if matches!(seg.kind, SurfaceKind::Ramp | SurfaceKind::ElevatedDeck) {
            let front_z = Interval::new(seg.z_start, seg.z_start + 0.6);
            let seg_x = Interval::from_center_radius(seg.lane.x_center(), LANE_WIDTH * 0.48);
            if s1.z.overlaps(front_z) && s1.x.overlaps(seg_x) {
                let elev_lo = seg.y_start.min(seg.y_end);
                if s0.y.min + config.max_step_up < elev_lo {
                    let wall_box = Aabb3::new(
                        Vec3::new(seg_x.min, 0.0, seg.z_start),
                        Vec3::new(seg_x.max, elev_lo, seg.z_start + 0.6),
                    )
                    .to_interval_box();
                    min_clr = min_clr.min(swept_envelope.separation(wall_box));
                    violated.push(seg.id);
                }
            }
        }
    }

    AbstractSafetyResult {
        safe: violated.is_empty(),
        min_abstract_clearance: if min_clr.is_finite() { min_clr } else { 99.0 },
        swept_envelope,
        violated_obstacle_ids: violated,
    }
}

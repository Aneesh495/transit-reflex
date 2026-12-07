use serde::{Deserialize, Serialize};

/// Discrete player and agent action space (identical contract for all controllers).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum Action {
    #[default]
    None,
    LaneLeft,
    LaneRight,
    Jump,
    Roll,
}

impl Action {
    /// All five legal discrete actions in canonical order.
    pub const ALL: [Self; 5] = [
        Self::None,
        Self::LaneLeft,
        Self::LaneRight,
        Self::Jump,
        Self::Roll,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::LaneLeft => "lane-left",
            Self::LaneRight => "lane-right",
            Self::Jump => "jump",
            Self::Roll => "roll",
        }
    }

    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::None),
            1 => Some(Self::LaneLeft),
            2 => Some(Self::LaneRight),
            3 => Some(Self::Jump),
            4 => Some(Self::Roll),
            _ => None,
        }
    }

    pub const fn to_u8(self) -> u8 {
        match self {
            Self::None => 0,
            Self::LaneLeft => 1,
            Self::LaneRight => 2,
            Self::Jump => 3,
            Self::Roll => 4,
        }
    }
}

/// Runner vertical/kinematic posture.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Posture {
    Standing,
    Airborne,
    Rolling,
}

impl Posture {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Standing => "standing",
            Self::Airborne => "airborne",
            Self::Rolling => "rolling",
        }
    }
}

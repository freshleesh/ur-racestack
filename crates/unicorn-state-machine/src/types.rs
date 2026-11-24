//! States, waypoint sources and the return sites of the transition functions.

/// `states_types.StateType`.
///
/// `Attack` is never produced by any transition in the original and is kept only so the state set
/// matches. `LostLine` lives for part of one tick: `step` replaces it with `GbTrack` before
/// publishing, so only the debug snapshot can show it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StateType {
    GbTrack,
    Trailing,
    Overtake,
    FtgOnly,
    Recovery,
    Attack,
    Start,
    LostLine,
}

impl StateType {
    /// The string published on `/state_machine` and in `BehaviorStrategy.state`.
    pub fn as_str(self) -> &'static str {
        match self {
            StateType::GbTrack => "GB_TRACK",
            StateType::Trailing => "TRAILING",
            StateType::Overtake => "OVERTAKE",
            StateType::FtgOnly => "FTGONLY",
            StateType::Recovery => "RECOVERY",
            StateType::Attack => "ATTACK",
            StateType::Start => "START",
            StateType::LostLine => "LOSTLINE",
        }
    }

    /// `[r, g, b]` of the `/state_marker` sphere (`visualize_state`).
    pub fn marker_color(self) -> [f32; 3] {
        match self {
            StateType::GbTrack => [0.0, 0.0, 1.0],
            StateType::Overtake => [1.0, 0.0, 0.0],
            StateType::Trailing => [1.0, 1.0, 0.0],
            StateType::Attack => [1.0, 0.0, 1.0],
            StateType::Recovery => [0.0, 1.0, 0.0],
            StateType::FtgOnly | StateType::Start | StateType::LostLine => [1.0, 1.0, 1.0],
        }
    }
}

/// `local_wpnts_src`. In the original it is a `StateType` used as a key into `self.states`, which
/// has no entry for TRAILING, ATTACK or LOSTLINE, so those values would raise `KeyError`. No
/// transition returns them; this type makes that impossible rather than merely absent.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WpntSource {
    GbTrack,
    Overtake,
    Recovery,
    Start,
    FtgOnly,
}

impl WpntSource {
    pub fn as_str(self) -> &'static str {
        match self {
            WpntSource::GbTrack => "GB_TRACK",
            WpntSource::Overtake => "OVERTAKE",
            WpntSource::Recovery => "RECOVERY",
            WpntSource::Start => "START",
            WpntSource::FtgOnly => "FTGONLY",
        }
    }
}

/// Every `return` statement of `state_transitions.py`. The golden test checks it per tick against
/// the line the Python tracer saw, via [`TransitionSite::python_line`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TransitionSite {
    RecoveryHold,
    TrailingFtg,
    OvertakeHoldEnemy,
    OvertakeHoldTtl,
    StartHold,
    FtgToGb,
    FtgToRecovery,
    FtgToOvertake,
    FtgHold,
    NoObstacleGb,
    NoObstacleRecovery,
    NoObstacleLost,
    ObstacleGb,
    ObstacleRecovery,
    ObstacleOvertake,
    ObstacleTrailingClose,
    ObstacleTrailingRecovery,
    ObstacleTrailingGbFree,
    ObstacleTrailingGbBlocked,
}

impl TransitionSite {
    pub fn python_line(self) -> u32 {
        match self {
            TransitionSite::RecoveryHold => 51,
            TransitionSite::TrailingFtg => 63,
            TransitionSite::OvertakeHoldEnemy => 73,
            TransitionSite::OvertakeHoldTtl => 76,
            TransitionSite::StartHold => 88,
            TransitionSite::FtgToGb => 104,
            TransitionSite::FtgToRecovery => 110,
            TransitionSite::FtgToOvertake => 113,
            TransitionSite::FtgHold => 115,
            TransitionSite::NoObstacleGb => 124,
            TransitionSite::NoObstacleRecovery => 128,
            TransitionSite::NoObstacleLost => 130,
            TransitionSite::ObstacleGb => 136,
            TransitionSite::ObstacleRecovery => 158,
            TransitionSite::ObstacleOvertake => 161,
            TransitionSite::ObstacleTrailingClose => 164,
            TransitionSite::ObstacleTrailingRecovery => 166,
            TransitionSite::ObstacleTrailingGbFree => 168,
            TransitionSite::ObstacleTrailingGbBlocked => 170,
        }
    }
}

/// What a transition function returned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TransitionRecord {
    pub state: StateType,
    pub src: WpntSource,
    pub site: TransitionSite,
}

/// A tick decided before the transition table is consulted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Override {
    ForceGbTrack,
    FtgZone,
}

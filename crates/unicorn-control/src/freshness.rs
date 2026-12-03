//! Input freshness for the controller: command zero when an input it drives on has stopped arriving.
//!
//! The controller runs on a timer and reuses the last message of each input. If localization stops
//! publishing (crash, lost, stuck graph), it would keep steering on a frozen pose. This tracks when each
//! input was last received (receive time on the node's clock, not the header stamp: the question is
//! "is the publisher alive", and header stamps are sensor times that are old by design) and reports the
//! first required input older than `max_age`.
//!
//! No ROS, no clock reads: the caller passes the times.

/// Inputs of `controller_manager` whose age is checked.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Input {
    /// `/car_state/odom`
    Odom,
    /// `/car_state/odom_frenet`
    Frenet,
    /// `/behavior_strategy`
    Behavior,
    /// `/scan` (follow-the-gap only)
    Scan,
}

impl Input {
    const ALL: [Input; 4] = [Input::Odom, Input::Frenet, Input::Behavior, Input::Scan];

    pub fn topic(self) -> &'static str {
        match self {
            Input::Odom => "/car_state/odom",
            Input::Frenet => "/car_state/odom_frenet",
            Input::Behavior => "/behavior_strategy",
            Input::Scan => "/scan",
        }
    }

    fn index(self) -> usize {
        self as usize
    }
}

/// Inputs required to follow the local waypoints (L1).
pub const REQUIRED_TRACKING: &[Input] = &[Input::Odom, Input::Frenet, Input::Behavior];
/// Inputs required in FTGONLY (steers on the scan; odom and the state machine must still be alive).
pub const REQUIRED_FTG: &[Input] = &[Input::Odom, Input::Behavior, Input::Scan];

/// The first required input that is too old.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stale {
    pub input: Input,
    /// Seconds since it was last received; `None` if never received.
    pub age: Option<f64>,
}

impl std::fmt::Display for Stale {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self.age {
            Some(a) => write!(f, "{} is {:.3} s old", self.input.topic(), a),
            None => write!(f, "{} never received", self.input.topic()),
        }
    }
}

/// What changed in this check, so the caller logs once per transition, not every tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Transition {
    None,
    BecameStale(Stale),
    Recovered,
}

#[derive(Debug, Clone)]
pub struct Freshness {
    /// Maximum age in seconds. Non-positive or non-finite disables the check.
    pub max_age: f64,
    last: [Option<f64>; 4],
    stale: bool,
}

impl Freshness {
    pub fn new(max_age: f64) -> Self {
        Self {
            max_age,
            last: [None; 4],
            stale: false,
        }
    }

    /// Record that `input` arrived at time `t` (seconds, same clock as `check`).
    pub fn mark(&mut self, input: Input, t: f64) {
        self.last[input.index()] = Some(t);
    }

    pub fn enabled(&self) -> bool {
        self.max_age.is_finite() && self.max_age > 0.0
    }

    /// The first of `required` that is older than `max_age` at `now`, or never received.
    /// A receive time after `now` (clock jumped back, e.g. a restarted sim clock) counts as age 0.
    pub fn stale(&self, required: &[Input], now: f64) -> Option<Stale> {
        if !self.enabled() {
            return None;
        }
        required
            .iter()
            .find_map(|&input| match self.last[input.index()] {
                None => Some(Stale { input, age: None }),
                Some(t) => {
                    let age = if now < t { 0.0 } else { now - t };
                    // Written so that a NaN age (NaN `now`) counts as stale.
                    if age <= self.max_age {
                        None
                    } else {
                        Some(Stale {
                            input,
                            age: Some(age),
                        })
                    }
                }
            })
    }

    /// `stale` plus the transition since the previous call.
    pub fn check(&mut self, required: &[Input], now: f64) -> (Option<Stale>, Transition) {
        let s = self.stale(required, now);
        let t = match (self.stale, s) {
            (false, Some(s)) => Transition::BecameStale(s),
            (true, None) => Transition::Recovered,
            _ => Transition::None,
        };
        self.stale = s.is_some();
        (s, t)
    }

    /// Last receive time of every input (for diagnostics).
    pub fn last_received(&self) -> impl Iterator<Item = (Input, Option<f64>)> + '_ {
        Input::ALL.iter().map(|&i| (i, self.last[i.index()]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn all_at(f: &mut Freshness, t: f64) {
        for i in Input::ALL {
            f.mark(i, t);
        }
    }

    #[test]
    fn fresh_inputs_pass() {
        let mut f = Freshness::new(0.2);
        all_at(&mut f, 10.0);
        assert_eq!(f.stale(REQUIRED_TRACKING, 10.19), None);
        assert_eq!(f.stale(REQUIRED_TRACKING, 10.2), None);
    }

    #[test]
    fn never_received_is_stale() {
        let mut f = Freshness::new(0.2);
        f.mark(Input::Odom, 1.0);
        f.mark(Input::Frenet, 1.0);
        assert_eq!(
            f.stale(REQUIRED_TRACKING, 1.0),
            Some(Stale {
                input: Input::Behavior,
                age: None
            })
        );
    }

    #[test]
    fn frozen_odom_is_reported() {
        let mut f = Freshness::new(0.2);
        all_at(&mut f, 0.0);
        // Everything but odom keeps arriving.
        for k in 1..=20 {
            let t = k as f64 * 0.02;
            f.mark(Input::Frenet, t);
            f.mark(Input::Behavior, t);
        }
        let s = f.stale(REQUIRED_TRACKING, 0.4).unwrap();
        assert_eq!(s.input, Input::Odom);
        assert!((s.age.unwrap() - 0.4).abs() < 1e-12);
    }

    #[test]
    fn frozen_behavior_is_reported() {
        let mut f = Freshness::new(0.2);
        all_at(&mut f, 0.0);
        f.mark(Input::Odom, 0.5);
        f.mark(Input::Frenet, 0.5);
        assert_eq!(
            f.stale(REQUIRED_TRACKING, 0.5).unwrap().input,
            Input::Behavior
        );
    }

    #[test]
    fn scan_only_required_in_ftg() {
        let mut f = Freshness::new(0.2);
        all_at(&mut f, 0.0);
        f.mark(Input::Odom, 1.0);
        f.mark(Input::Frenet, 1.0);
        f.mark(Input::Behavior, 1.0);
        assert_eq!(f.stale(REQUIRED_TRACKING, 1.0), None);
        assert_eq!(f.stale(REQUIRED_FTG, 1.0).unwrap().input, Input::Scan);
    }

    #[test]
    fn transitions_once_each_way() {
        let mut f = Freshness::new(0.2);
        all_at(&mut f, 0.0);
        assert_eq!(f.check(REQUIRED_TRACKING, 0.1).1, Transition::None);
        assert!(matches!(
            f.check(REQUIRED_TRACKING, 0.3).1,
            Transition::BecameStale(_)
        ));
        assert_eq!(f.check(REQUIRED_TRACKING, 0.35).1, Transition::None);
        all_at(&mut f, 0.4);
        assert_eq!(f.check(REQUIRED_TRACKING, 0.41).1, Transition::Recovered);
        assert_eq!(f.check(REQUIRED_TRACKING, 0.42).1, Transition::None);
    }

    #[test]
    fn disabled_never_stale() {
        for max in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let f = Freshness::new(max);
            assert_eq!(f.stale(REQUIRED_TRACKING, 100.0), None, "max_age {max}");
        }
    }

    #[test]
    fn clock_back_or_nan_now() {
        let mut f = Freshness::new(0.2);
        all_at(&mut f, 5.0);
        assert_eq!(f.stale(REQUIRED_TRACKING, 1.0), None);
        assert!(f.stale(REQUIRED_TRACKING, f64::NAN).is_some());
    }
}

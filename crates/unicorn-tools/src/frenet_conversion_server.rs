//! Frenet conversion services (`frenet_conversion_server_node.py`).
//!
//! Without a trajectory the original logs a warning and returns a default response; these methods
//! return `None` for that case.

use unicorn_core::spline::SplineError;
use unicorn_core::{FrenetConverter, Wpnt};

#[derive(Debug, thiserror::Error, PartialEq)]
pub enum FrenetServerError {
    #[error("request arrays differ in length: {0} and {1}")]
    LengthMismatch(usize, usize),
    #[error("bad waypoints: {0}")]
    Waypoints(String),
}

impl From<SplineError> for FrenetServerError {
    fn from(e: SplineError) -> Self {
        Self::Waypoints(e.to_string())
    }
}

/// The four service names, plain or perception variants, in the order glob2frenet, glob2frenetarr,
/// frenet2glob, frenet2globarr.
pub fn service_names(perception_only: bool) -> [&'static str; 4] {
    if perception_only {
        [
            "convert_glob2frenet_perception_service",
            "convert_glob2frenetarr_perception_service",
            "convert_frenet2glob_perception_service",
            "convert_frenet2globarr_perception_service",
        ]
    } else {
        [
            "convert_glob2frenet_service",
            "convert_glob2frenetarr_service",
            "convert_frenet2glob_service",
            "convert_frenet2globarr_service",
        ]
    }
}

pub(crate) fn converter_from_wpnts(wpnts: &[Wpnt]) -> Result<FrenetConverter, SplineError> {
    let x: Vec<f64> = wpnts.iter().map(|w| w.x_m).collect();
    let y: Vec<f64> = wpnts.iter().map(|w| w.y_m).collect();
    let psi: Vec<f64> = wpnts.iter().map(|w| w.psi_rad).collect();
    FrenetConverter::new(&x, &y, Some(&psi))
}

#[derive(Debug, Clone, Default)]
pub struct FrenetConversionServer {
    converter: Option<FrenetConverter>,
}

impl FrenetConversionServer {
    pub fn new() -> Self {
        Self::default()
    }

    /// `/global_waypoints` callback.
    pub fn on_global_waypoints(&mut self, wpnts: &[Wpnt]) -> Result<(), FrenetServerError> {
        self.converter = Some(converter_from_wpnts(wpnts)?);
        Ok(())
    }

    /// `(s, d, idx)`.
    pub fn glob2frenet(&self, x: f64, y: f64) -> Option<(f64, f64, i64)> {
        let c = self.converter.as_ref()?;
        let (s, d) = c.get_frenet(x, y);
        Some((s, d, c.closest_index(x, y) as i64))
    }

    /// `(s[], d[], idx[])`.
    #[allow(clippy::type_complexity)]
    pub fn glob2frenet_arr(
        &self,
        x: &[f64],
        y: &[f64],
    ) -> Result<Option<(Vec<f64>, Vec<f64>, Vec<i64>)>, FrenetServerError> {
        if x.len() != y.len() {
            return Err(FrenetServerError::LengthMismatch(x.len(), y.len()));
        }
        let Some(c) = self.converter.as_ref() else {
            return Ok(None);
        };
        let mut out = (
            Vec::with_capacity(x.len()),
            Vec::with_capacity(x.len()),
            Vec::with_capacity(x.len()),
        );
        for (&px, &py) in x.iter().zip(y) {
            let (s, d) = c.get_frenet(px, py);
            out.0.push(s);
            out.1.push(d);
            out.2.push(c.closest_index(px, py) as i64);
        }
        Ok(Some(out))
    }

    pub fn frenet2glob(&self, s: f64, d: f64) -> Option<(f64, f64)> {
        Some(self.converter.as_ref()?.get_cartesian(s, d))
    }

    #[allow(clippy::type_complexity)]
    pub fn frenet2glob_arr(
        &self,
        s: &[f64],
        d: &[f64],
    ) -> Result<Option<(Vec<f64>, Vec<f64>)>, FrenetServerError> {
        if s.len() != d.len() {
            return Err(FrenetServerError::LengthMismatch(s.len(), d.len()));
        }
        let Some(c) = self.converter.as_ref() else {
            return Ok(None);
        };
        Ok(Some(
            s.iter()
                .zip(d)
                .map(|(&si, &di)| c.get_cartesian(si, di))
                .unzip(),
        ))
    }
}

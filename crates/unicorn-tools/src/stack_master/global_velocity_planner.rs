//! Velocity (re)planner tuning (`stack_master/scripts/global_velocity_planner.py`).
//!
//! The profile itself comes from `vel_planner`, ported separately to `unicorn-globalplan`, so this
//! module takes it through the narrow [`VelProfilePlanner`] seam instead of depending on it.

use std::path::Path;
use unicorn_core::Wpnt;

/// Column-major-free table: rows of a veh_dyn_info csv.
pub type Table = Vec<Vec<f64>>;

#[derive(Debug, thiserror::Error)]
pub enum VelPlanError {
    #[error("cannot read {0}: {1}")]
    Io(String, std::io::Error),
    #[error("Specified config file does not exist or is empty!")]
    MissingIni,
    #[error("ini is missing {0}")]
    MissingKey(&'static str),
    #[error("bad json in {0}: {1}")]
    Json(&'static str, serde_json::Error),
    #[error("bad csv {0}: {1}")]
    Csv(String, String),
    #[error("planner failed: {0}")]
    Planner(String),
    #[error("planner returned {got} speeds for {want} waypoints")]
    ProfileLength { got: usize, want: usize },
}

/// All arguments of `calc_vel_profile` as called by this node.
#[derive(Debug, Clone, PartialEq)]
pub struct VelProfileInput<'a> {
    pub ggv: &'a Table,
    pub ax_max_machines: &'a Table,
    pub b_ax_max_machines: &'a Table,
    pub v_max: f64,
    pub kappa: Vec<f64>,
    pub el_lengths: Vec<f64>,
    pub closed: bool,
    pub filt_window: Option<i64>,
    pub dyn_model_exp: f64,
    pub drag_coeff: f64,
    pub m_veh: f64,
}

/// The seam to `vel_planner.calc_vel_profile`.
pub trait VelProfilePlanner {
    fn calc_vel_profile(&self, input: &VelProfileInput<'_>) -> Result<Vec<f64>, String>;
}

/// Reads one `key = value` from a configparser `[GENERAL_OPTIONS]` section, joining the indented
/// continuation lines and skipping comment lines, as `configparser` does.
fn ini_value(text: &str, key: &str) -> Option<String> {
    let mut in_section = false;
    let mut value: Option<String> = None;
    for line in text.lines() {
        let trimmed = line.trim();
        if value.is_some() {
            if trimmed.starts_with('#') || trimmed.starts_with(';') {
                continue;
            }
            if !trimmed.is_empty() && line.starts_with(char::is_whitespace) {
                if let Some(v) = value.as_mut() {
                    v.push('\n');
                    v.push_str(trimmed);
                }
                continue;
            }
            if trimmed.is_empty() {
                continue;
            }
            return value;
        }
        if trimmed.starts_with('[') {
            in_section = trimmed == "[GENERAL_OPTIONS]";
            continue;
        }
        if in_section && !line.starts_with(char::is_whitespace) && !trimmed.starts_with('#') {
            if let Some((k, v)) = trimmed.split_once('=') {
                if k.trim() == key {
                    value = Some(v.trim().to_string());
                }
            }
        }
    }
    value
}

/// `np.loadtxt(comments='#', delimiter=',')`, with the row width and limit checks of
/// `tph.import_veh_dyn_info`.
fn load_csv(path: &Path, columns: usize, max_v: f64) -> Result<Table, VelPlanError> {
    let name = path.display().to_string();
    let text = std::fs::read_to_string(path).map_err(|e| VelPlanError::Io(name.clone(), e))?;
    let mut rows = Vec::new();
    for line in text.lines() {
        let line = line.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let row = line
            .split(',')
            .map(|c| {
                c.trim()
                    .parse::<f64>()
                    .map_err(|e| VelPlanError::Csv(name.clone(), e.to_string()))
            })
            .collect::<Result<Vec<_>, _>>()?;
        if row.len() != columns {
            return Err(VelPlanError::Csv(
                name,
                format!("expected {columns} columns"),
            ));
        }
        if row[0] < 0.0 || row[1..].iter().any(|&a| a < 0.0 || a > max_v) {
            return Err(VelPlanError::Csv(name, "values seem unreasonable".into()));
        }
        rows.push(row);
    }
    Ok(rows)
}

fn np_savetxt(rows: &Table, fmt: &[usize], header: &str) -> String {
    let mut out = format!("{header}\n");
    for row in rows {
        let cells: Vec<String> = row
            .iter()
            .zip(fmt)
            .map(|(v, p)| format!("{v:.p$}", p = *p))
            .collect();
        out.push_str(&cells.join(","));
        out.push('\n');
    }
    out
}

/// The three csv files `_save_csvs` writes, as `(file name, contents)`.
pub type CsvFiles = [(&'static str, String); 3];

#[derive(Debug, Clone)]
pub struct VelocityPlanner {
    pub v_max: f64,
    pub drag_coeff: f64,
    pub m_veh: f64,
    pub filt_window: Option<i64>,
    pub dyn_model_exp: f64,
    pub ax_max_motor: f64,
    pub ax_max_brake: f64,
    pub a_y_max: f64,
    pub a_x_max: f64,
    pub ggv: Table,
    pub ax_max_machines: Table,
    pub b_ax_max_machines: Table,
    /// Ignore a message identical to this node's last output, ending the self-subscription loop
    /// (`global_velocity_planner.py:129-131`). Default false.
    pub fix_velocity_feedback: bool,
    last_output: Option<Vec<Wpnt>>,
}

/// Field-for-field equality by bits, so that a NaN field still counts as the same message.
fn same_wpnts(a: &[Wpnt], b: &[Wpnt]) -> bool {
    let bits = |w: &Wpnt| {
        [
            w.s_m,
            w.d_m,
            w.x_m,
            w.y_m,
            w.d_right,
            w.d_left,
            w.psi_rad,
            w.kappa_radpm,
            w.vx_mps,
            w.ax_mps2,
        ]
        .map(f64::to_bits)
    };
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(x, y)| x.id == y.id && bits(x) == bits(y))
}

impl VelocityPlanner {
    /// `__init__`, reading `<config_dir>/racecar_f110.ini` and `<config_dir>/veh_dyn_info/*.csv`,
    /// then applying the limits the original hardcodes over them.
    pub fn from_config_dir(config_dir: &Path) -> Result<Self, VelPlanError> {
        let ini = std::fs::read_to_string(config_dir.join("racecar_f110.ini"))
            .map_err(|_| VelPlanError::MissingIni)?;
        let veh: serde_json::Value = serde_json::from_str(
            &ini_value(&ini, "veh_params").ok_or(VelPlanError::MissingKey("veh_params"))?,
        )
        .map_err(|e| VelPlanError::Json("veh_params", e))?;
        let opts: serde_json::Value = serde_json::from_str(
            &ini_value(&ini, "vel_calc_opts").ok_or(VelPlanError::MissingKey("vel_calc_opts"))?,
        )
        .map_err(|e| VelPlanError::Json("vel_calc_opts", e))?;
        let num = |v: &serde_json::Value, k: &'static str| {
            v[k].as_f64().ok_or(VelPlanError::MissingKey(k))
        };
        let dyn_dir = config_dir.join("veh_dyn_info");
        let mut ggv = load_csv(&dyn_dir.join("ggv.csv"), 3, 50.0)?;
        let mut ax = load_csv(&dyn_dir.join("ax_max_machines.csv"), 2, 20.0)?;
        let mut bx = load_csv(&dyn_dir.join("b_ax_max_machines.csv"), 2, 20.0)?;

        let (v_max, ax_max_motor, ax_max_brake, dyn_model_exp, a_y_max, a_x_max) =
            (12.0, 6.0, 8.0, 1.0, 6.0, 8.0);
        for r in &mut ggv {
            r[1] = a_x_max;
            r[2] = a_y_max;
        }
        for r in &mut ax {
            r[1] = ax_max_motor;
        }
        for r in &mut bx {
            r[1] = ax_max_brake;
        }
        Ok(Self {
            v_max,
            drag_coeff: num(&veh, "dragcoeff")?,
            m_veh: num(&veh, "mass")?,
            filt_window: opts["vel_profile_conv_filt_window"].as_i64(),
            dyn_model_exp,
            ax_max_motor,
            ax_max_brake,
            a_y_max,
            a_x_max,
            ggv,
            ax_max_machines: ax,
            b_ax_max_machines: bx,
            fix_velocity_feedback: false,
            last_output: None,
        })
    }

    /// `_save_csvs`, returning the file contents for the node to write.
    pub fn csv_files(&self) -> CsvFiles {
        [
            (
                "ggv.csv",
                np_savetxt(&self.ggv, &[1, 2, 2], "# v_mps,ax_max_mps2,ay_max_mps2"),
            ),
            (
                "ax_max_machines.csv",
                np_savetxt(
                    &self.ax_max_machines,
                    &[2, 2],
                    "#v_mps, ax_max_machines_mps2",
                ),
            ),
            (
                "b_ax_max_machines.csv",
                np_savetxt(
                    &self.b_ax_max_machines,
                    &[2, 2],
                    "#v_mps, ax_max_machines_mps2",
                ),
            ),
        ]
    }

    /// The node's callback: what to publish for a message on `/global_waypoints`, or `None` when
    /// `fix_velocity_feedback` recognises the message as this node's own output. r2r has no
    /// `ignore_local_publications`, and comparing content also recognises a republished copy.
    pub fn on_message(
        &mut self,
        mut wpnts: Vec<Wpnt>,
        planner: &dyn VelProfilePlanner,
    ) -> Result<Option<Vec<Wpnt>>, VelPlanError> {
        if self.fix_velocity_feedback
            && self
                .last_output
                .as_deref()
                .is_some_and(|l| same_wpnts(l, &wpnts))
        {
            return Ok(None);
        }
        self.on_waypoints(&mut wpnts, planner)?;
        if self.fix_velocity_feedback {
            self.last_output = Some(wpnts.clone());
        }
        Ok(Some(wpnts))
    }

    /// `wpnts_callback`: rewrites `vx_mps` and `ax_mps2` in place. As in the original the element
    /// length is fixed at 0.1 m whatever the waypoints' spacing.
    pub fn on_waypoints(
        &self,
        wpnts: &mut [Wpnt],
        planner: &dyn VelProfilePlanner,
    ) -> Result<(), VelPlanError> {
        let input = VelProfileInput {
            ggv: &self.ggv,
            ax_max_machines: &self.ax_max_machines,
            b_ax_max_machines: &self.b_ax_max_machines,
            v_max: self.v_max,
            kappa: wpnts.iter().map(|w| w.kappa_radpm).collect(),
            el_lengths: vec![0.1; wpnts.len()],
            closed: true,
            filt_window: self.filt_window,
            dyn_model_exp: self.dyn_model_exp,
            drag_coeff: self.drag_coeff,
            m_veh: self.m_veh,
        };
        let vx = planner
            .calc_vel_profile(&input)
            .map_err(VelPlanError::Planner)?;
        if vx.len() != wpnts.len() {
            return Err(VelPlanError::ProfileLength {
                got: vx.len(),
                want: wpnts.len(),
            });
        }
        for (i, w) in wpnts.iter_mut().enumerate() {
            w.vx_mps = vx[i];
            // tph.calc_ax_profile over the closed profile.
            let next = if i + 1 == vx.len() { vx[0] } else { vx[i + 1] };
            w.ax_mps2 = (next * next - vx[i] * vx[i]) / (2.0 * 0.1);
        }
        Ok(())
    }
}

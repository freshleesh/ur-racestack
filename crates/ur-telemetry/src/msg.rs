//! Message types. Times `t` are seconds on the producer's clock (sim time for bench
//! replays, the car's ROS/system time live). Distances in metres, angles in radians, speeds
//! in m/s, polylines in the map frame. Floats are `f32` to keep the stream small.

use serde::{Deserialize, Serialize};

/// Everything that flows car → viewer, and everything stored in a recording.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Msg {
    /// Server reply to the client hello (live only).
    Hello(ServerHello),
    /// Where the data comes from.
    Meta(Meta),
    /// Static track: raceline, bounds, sectors, scenario boxes.
    Track(Track),
    /// Static occupancy map (run-length encoded).
    Map(MapImage),
    /// One car's state and commands (high rate).
    Car(CarState),
    /// Stack internals of one car: state machine state and paths (low rate).
    Stack(StackState),
    /// Detected obstacles of one car's perception (low rate).
    Obstacles(Obstacles),
    /// Downsampled laser scan (optional, off by default).
    Scan(Scan),
    /// Discrete events: laps, collisions, passes, commands, notes.
    Event(Event),
    /// Reply to a command.
    Ack(CommandAck),
    /// Reply to a ping (clock offset and round trip).
    Pong(Pong),
    /// Link statistics of this client's connection, about once a second.
    Stats(LinkStats),
    /// Named scalar values of one car (driver internals: filter amount, μ estimate, …).
    /// Appended last, so files without it still read; older viewers cannot read files that
    /// contain it.
    Metrics(Metrics),
}

impl Msg {
    /// Producer timestamp, if the message has one.
    pub fn t(&self) -> Option<f64> {
        match self {
            Msg::Car(m) => Some(m.t),
            Msg::Stack(m) => Some(m.t),
            Msg::Obstacles(m) => Some(m.t),
            Msg::Scan(m) => Some(m.t),
            Msg::Event(m) => Some(m.t),
            Msg::Ack(m) => Some(m.t),
            Msg::Stats(m) => Some(m.t),
            Msg::Metrics(m) => Some(m.t),
            _ => None,
        }
    }
}

/// Everything that flows viewer → car.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ClientMsg {
    Hello(ClientHello),
    Ping(Ping),
    Command(CommandReq),
    /// Flow control: total bytes this client has read from the stream so far. The car keeps
    /// at most a window of unacknowledged bytes in flight; beyond it frames wait in the
    /// latest-wins slots (and are replaced), so lag cannot build up in network buffers.
    Credit(u64),
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ClientHello {
    pub version: u16,
    /// Free-form client name for the car's log.
    pub client: String,
    /// Shared token configured on the car; required for commands.
    pub token: String,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ServerHello {
    pub version: u16,
    /// False when the connection is refused (version mismatch, telemetry token required,
    /// too many clients); `reason` says why and the server closes the connection.
    pub accepted: bool,
    pub reason: String,
    /// Car / session name.
    pub car: String,
    /// Commands this server accepts (`initial_pose`), empty when commands are off.
    pub commands: Vec<String>,
    /// Whether this client's token was accepted (commands allowed).
    pub authenticated: bool,
    /// Server clock at send time.
    pub server_t: f64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Ping {
    /// Client clock at send time.
    pub client_t: f64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Pong {
    pub client_t: f64,
    pub server_t: f64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct LinkStats {
    pub t: f64,
    /// Frames sent to this client and frames dropped for it (replaced in a latest-wins
    /// slot before they could be sent), since it connected.
    pub sent: u64,
    pub dropped: u64,
    /// Bytes per second sent to this client over the last interval.
    pub bytes_per_s: f64,
    pub clients: u32,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Meta {
    /// `bench`, `ros` or `recording`.
    pub source: String,
    /// Run label, e.g. `mppi · static_obs3 · f · seed 0`.
    pub label: String,
    /// Free-form details as JSON text.
    pub info: String,
}

/// Sector kinds in `Track::sectors`.
pub mod sector {
    /// Overtaking sector, `flag` = whether overtaking is allowed there.
    pub const OVERTAKE: u8 = 0;
    /// Speed (scaling) sector.
    pub const SPEED: u8 = 1;
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Sector {
    pub s0: f32,
    pub s1: f32,
    pub kind: u8,
    pub flag: bool,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Track {
    pub name: String,
    /// Raceline points `[x, y, s, v_ref]`.
    pub raceline: Vec<[f32; 4]>,
    pub left: Vec<[f32; 2]>,
    pub right: Vec<[f32; 2]>,
    pub length: f32,
    pub sectors: Vec<Sector>,
    /// Static obstacles of a scenario `[x, y, yaw, length, width]` (bench only).
    pub boxes: Vec<[f32; 5]>,
}

impl Track {
    /// `[s0, s1, flag]` of the overtaking sectors.
    pub fn ot_sectors(&self) -> impl Iterator<Item = &Sector> {
        self.sectors.iter().filter(|s| s.kind == sector::OVERTAKE)
    }
}

/// Occupancy map, cells row-major from `origin` (bottom-left), value 0 free … 100 occupied,
/// 255 unknown, run-length encoded as `(value, run)` pairs.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct MapImage {
    pub resolution: f32,
    /// `[x, y, yaw]` of cell (0, 0).
    pub origin: [f32; 3],
    pub width: u32,
    pub height: u32,
    pub rle: Vec<(u8, u32)>,
}

impl MapImage {
    pub fn encode(
        resolution: f32,
        origin: [f32; 3],
        width: u32,
        height: u32,
        cells: &[u8],
    ) -> Self {
        let mut rle: Vec<(u8, u32)> = Vec::new();
        for &c in cells {
            match rle.last_mut() {
                Some((v, n)) if *v == c && *n < u32::MAX => *n += 1,
                _ => rle.push((c, 1)),
            }
        }
        Self {
            resolution,
            origin,
            width,
            height,
            rle,
        }
    }

    pub fn cells(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity((self.width * self.height) as usize);
        for &(v, n) in &self.rle {
            out.extend(std::iter::repeat_n(v, n as usize));
        }
        out.resize((self.width * self.height) as usize, 255);
        out
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct CarState {
    pub t: f64,
    /// Car id within the run, e.g. `ego`, `opp`.
    pub car: String,
    pub x: f32,
    pub y: f32,
    pub yaw: f32,
    /// Body-frame velocity and yaw rate.
    pub vx: f32,
    pub vy: f32,
    pub r: f32,
    /// Body-frame acceleration [m/s²] (longitudinal, lateral), low-pass filtered.
    pub ax: f32,
    pub ay: f32,
    /// Steering angle state (measured or simulated) and the commanded steering.
    pub steer: f32,
    pub cmd_steer: f32,
    pub cmd_speed: f32,
    /// Speed the planner wants here; NaN if unknown.
    pub target_speed: f32,
    /// Frenet coordinates on the track's raceline.
    pub s: f32,
    pub d: f32,
}

impl CarState {
    pub fn speed(&self) -> f32 {
        self.vx.hypot(self.vy)
    }
}

/// A polyline `[x, y]`.
pub type Path = Vec<[f32; 2]>;

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct StackState {
    pub t: f64,
    pub car: String,
    /// State machine state (`GB_TRACK`, `TRAILING`, `OVERTAKE`, `RECOVERY`, …) or the
    /// driver's mode for drivers without one.
    pub state: String,
    /// Local path `[x, y, v]` the controller tracks.
    pub local: Vec<[f32; 3]>,
    /// Latest avoidance (overtake) spline, if any.
    pub avoid: Path,
    /// Latest recovery spline, if any.
    pub recovery: Path,
    /// Opponent prediction.
    pub pred: Path,
    /// The controller's own predicted trajectory (MPC, MPPI), if any.
    pub ego_pred: Path,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Metrics {
    pub t: f64,
    pub car: String,
    pub values: Vec<(String, f32)>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Obstacles {
    pub t: f64,
    pub car: String,
    /// `[x, y, size, is_static (0/1)]`.
    pub dets: Vec<[f32; 4]>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Scan {
    pub t: f64,
    pub car: String,
    pub angle_min: f32,
    pub angle_inc: f32,
    /// Ranges in millimetres (0 = invalid).
    pub ranges_mm: Vec<u16>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Event {
    pub t: f64,
    pub car: String,
    /// `lap`, `collision`, `crash`, `contact`, `command`, `info`.
    pub kind: String,
    pub text: String,
    /// Lap time for `lap` events.
    pub value: Option<f64>,
}

/// Commands the viewer may send. Deliberately only localisation help: there are no drive,
/// speed, state-machine or parameter commands, and none will be added (docs/PITWALL.md).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Command {
    /// RViz "2D Pose Estimate": published on `/initialpose` (frame `map`).
    SetInitialPose {
        x: f32,
        y: f32,
        yaw: f32,
        /// Variances `[xx, yy, yaw-yaw]`.
        cov: [f32; 3],
    },
}

impl Command {
    /// Name used in the car's `allow_commands` list.
    pub fn name(&self) -> &'static str {
        match self {
            Command::SetInitialPose { .. } => "initial_pose",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CommandReq {
    /// Client-chosen id, echoed in the ack.
    pub id: u32,
    pub cmd: Command,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct CommandAck {
    pub t: f64,
    pub id: u32,
    pub ok: bool,
    /// What was done, or why it was refused.
    pub message: String,
}

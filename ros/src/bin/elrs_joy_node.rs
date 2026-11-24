//! ROS 2 node for `unicorn_tools::elrs_joy`. Replaces `sensor/elrs_joy/elrs_joy/elrs_joy_node.py`.
//!
//! Hardware behaviour is unverified: the smoke test used a pseudo-terminal, not a receiver.
//!
//! The port is opened here rather than through a serial crate, so 420000 baud goes through a raw
//! `TCSETS2` ioctl, as pyserial does. That is the only `unsafe` in the crate's nodes: no std API
//! sets a non-standard baud rate.

use futures::{executor::LocalPool, task::LocalSpawnExt};
use r2r::sensor_msgs::msg::Joy;
use r2r::std_msgs::msg::{Int32MultiArray, String as StringMsg};
use r2r::QosProfile;
use std::fs::File;
use std::io::{ErrorKind, Read};
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::time::{Duration, Instant};
use unicorn_nodes::tools::{now_of, ros_clock, Params};
use unicorn_nodes::{spin, stamp_from, NodeResult};
use unicorn_tools::elrs_joy::{ElrsJoy, ElrsParams};

const O_NONBLOCK: i32 = 0o4000;
const O_NOCTTY: i32 = 0o400;

/// `struct termios2` from `asm-generic/termbits.h`.
#[repr(C)]
#[derive(Default)]
struct Termios2 {
    c_iflag: u32,
    c_oflag: u32,
    c_cflag: u32,
    c_lflag: u32,
    c_line: u8,
    c_cc: [u8; 19],
    c_ispeed: u32,
    c_ospeed: u32,
}

const TCGETS2: u64 = 0x802C_542A;
const TCSETS2: u64 = 0x402C_542B;
const CBAUD: u32 = 0o010017;
const BOTHER: u32 = 0o010000;
const CSIZE: u32 = 0o60;
const CS8: u32 = 0o60;
const CSTOPB: u32 = 0o100;
const PARENB: u32 = 0o400;
const CREAD: u32 = 0o200;
const CLOCAL: u32 = 0o4000;

extern "C" {
    fn ioctl(fd: i32, request: u64, ...) -> i32;
}

/// 8N1, raw, at any baud rate.
fn configure(file: &File, baud: u32) -> std::io::Result<()> {
    let fd = file.as_raw_fd();
    let mut t = Termios2::default();
    // SAFETY: `fd` is open for the duration of the call and `t` matches the kernel's `termios2`.
    if unsafe { ioctl(fd, TCGETS2, &mut t as *mut Termios2) } != 0 {
        return Err(std::io::Error::last_os_error());
    }
    t.c_iflag = 0;
    t.c_oflag = 0;
    t.c_lflag = 0;
    t.c_cflag &= !(CBAUD | CSIZE | CSTOPB | PARENB);
    t.c_cflag |= BOTHER | CS8 | CREAD | CLOCAL;
    t.c_ispeed = baud;
    t.c_ospeed = baud;
    // SAFETY: as above.
    if unsafe { ioctl(fd, TCSETS2, &t as *const Termios2) } != 0 {
        return Err(std::io::Error::last_os_error());
    }
    Ok(())
}

fn connect(port: &str, baud: u32) -> std::io::Result<File> {
    let file = std::fs::OpenOptions::new()
        .read(true)
        .custom_flags(O_NONBLOCK | O_NOCTTY)
        .open(port)?;
    configure(&file, baud)?;
    Ok(file)
}

fn usizes(v: Option<Vec<i64>>, default: Vec<usize>) -> Result<Vec<usize>, String> {
    match v {
        Some(v) => v
            .into_iter()
            .map(|i| usize::try_from(i).map_err(|_| format!("negative index {i} in layout")))
            .collect(),
        None => Ok(default),
    }
}

fn i32s(v: Option<Vec<i64>>, default: Vec<i32>) -> Vec<i32> {
    v.map_or(default, |v| v.into_iter().map(|i| i as i32).collect())
}

fn read_params(p: &Params) -> Result<ElrsParams, String> {
    let d = ElrsParams::default();
    Ok(ElrsParams {
        port: p.string("port", &d.port),
        baud_rate: p.i64("baud_rate", d.baud_rate),
        enable_crc: p.bool("enable_crc", d.enable_crc),
        frame_id: p.string("frame_id", &d.frame_id),
        publish_rate: p.i64("publish_rate", d.publish_rate),
        num_axes: p.i64("num_axes", d.num_axes as i64).max(0) as usize,
        num_buttons: p.i64("num_buttons", d.num_buttons as i64).max(0) as usize,
        axes_joy_indices: usizes(p.i64s("axes_joy_indices"), d.axes_joy_indices)?,
        axes_crsf_channels: usizes(p.i64s("axes_crsf_channels"), d.axes_crsf_channels)?,
        button_joy_indices: usizes(p.i64s("button_joy_indices"), d.button_joy_indices)?,
        button_crsf_channels: usizes(p.i64s("button_crsf_channels"), d.button_crsf_channels)?,
        button_invert: p.i64s("button_invert").unwrap_or(d.button_invert),
        button_threshold: p.i64("button_threshold", i64::from(d.button_threshold)) as i32,
        axes_invert: p.f64s("axes_invert").unwrap_or(d.axes_invert),
        axes_cal_min: i32s(p.i64s("axes_cal_min"), d.axes_cal_min),
        axes_cal_mid: i32s(p.i64s("axes_cal_mid"), d.axes_cal_mid),
        axes_cal_max: i32s(p.i64s("axes_cal_max"), d.axes_cal_max),
        deadzone: p.f64("deadzone", d.deadzone),
        failsafe_timeout: p.f64("failsafe_timeout", d.failsafe_timeout),
        debug_stats_hz: p.f64("debug_stats_hz", d.debug_stats_hz),
        settling_sec: p.f64("settling_sec", d.settling_sec),
        lb_pressed_max: p.i64("lb_pressed_max", i64::from(d.lb_pressed_max)) as i32,
        lb_idle_min: p.i64("lb_idle_min", i64::from(d.lb_idle_min)) as i32,
        lb_idle_max: p.i64("lb_idle_max", i64::from(d.lb_idle_max)) as i32,
        lb_released_min: p.i64("lb_released_min", i64::from(d.lb_released_min)) as i32,
        lb_debounce_frames: p.i64("lb_debounce_frames", d.lb_debounce_frames),
        a_debounce_frames: p.i64("a_debounce_frames", d.a_debounce_frames),
        rb_stability_frames: p
            .i64("rb_stability_frames", d.rb_stability_frames as i64)
            .max(0) as usize,
        rb_released_min: p.i64("rb_released_min", i64::from(d.rb_released_min)) as i32,
        rb_jerk_max: p.i64("rb_jerk_max", i64::from(d.rb_jerk_max)) as i32,
        fix_elrs_relink: p.bool("fix_elrs_relink", d.fix_elrs_relink),
    })
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "elrs_joy_node", "")?;
    let params = read_params(&Params::of(&node))?;
    let logger = node.logger().to_owned();
    let clock = ros_clock(&mut node);
    let (port, baud, rate) = (
        params.port.clone(),
        params.baud_rate as u32,
        params.publish_rate,
    );
    if rate <= 0 {
        return Err(format!("publish_rate must be positive, got {rate}").into());
    }
    let frame_id = params.frame_id.clone();
    let now0 = now_of(&clock).map_or(0.0, |d| d.as_nanos() as f64 / 1e9);
    let mut elrs = ElrsJoy::new(params, now0)?;

    let joy_pub = node.create_publisher::<Joy>("joy", QosProfile::default())?;
    let dbg_pub =
        node.create_publisher::<Int32MultiArray>("~/debug_channels", QosProfile::default())?;
    let stats_pub = node.create_publisher::<StringMsg>("~/debug_stats", QosProfile::default())?;

    // The original exits if the port cannot be opened at startup, and retries once it has run.
    let mut serial =
        Some(connect(&port, baud).map_err(|e| format!("Failed to open serial port {port}: {e}"))?);
    r2r::log_info!(&logger, "Serial port {port} opened at {baud} baud");
    r2r::log_info!(&logger, "ELRS Joy Node started");

    let pool = LocalPool::new();
    let mut timer = node.create_wall_timer(Duration::from_secs_f64(1.0 / rate as f64))?;
    pool.spawner().spawn_local(async move {
        let mut buf = [0u8; 4096];
        let mut last_retry = Instant::now();
        let to_msg = |j: &unicorn_tools::elrs_joy::Joy,
                      stamp: r2r::builtin_interfaces::msg::Time| {
            let mut m = Joy {
                axes: j.axes.iter().map(|&a| a as f32).collect(),
                buttons: j.buttons.clone(),
                ..Default::default()
            };
            m.header.stamp = stamp;
            m.header.frame_id = frame_id.clone();
            m
        };
        while timer.tick().await.is_ok() {
            let Some(now) = now_of(&clock) else {
                continue;
            };
            let now_s = now.as_nanos() as f64 / 1e9;
            let Some(file) = serial.as_mut() else {
                if last_retry.elapsed() >= Duration::from_secs(1) {
                    last_retry = Instant::now();
                    match connect(&port, baud) {
                        Ok(f) => {
                            r2r::log_info!(&logger, "Serial port {port} opened at {baud} baud");
                            serial = Some(f);
                        }
                        Err(e) => r2r::log_error!(&logger, "Failed to open serial port: {e}"),
                    }
                }
                continue;
            };
            let n = match file.read(&mut buf) {
                Ok(n) => n,
                Err(e) if e.kind() == ErrorKind::WouldBlock => 0,
                Err(e) => {
                    r2r::log_error!(&logger, "Serial error: {e}. Reconnecting...");
                    elrs.on_serial_error();
                    serial = None;
                    last_retry = Instant::now();
                    continue;
                }
            };
            let out = elrs.spin_once(&buf[..n], now_s);
            let stamp = stamp_from(now);
            if out.published_joy {
                let _ = joy_pub.publish(&to_msg(elrs.joy(), stamp.clone()));
                let _ = dbg_pub.publish(&Int32MultiArray {
                    data: elrs.channels.to_vec(),
                    ..Default::default()
                });
            }
            if out.published_failsafe {
                r2r::log_warn!(&logger, "CRSF signal lost!");
                let _ = joy_pub.publish(&to_msg(elrs.failsafe_joy(), stamp));
            }
            for line in &out.stats_lines {
                r2r::log_info!(&logger, "{line}");
            }
            if let Some(text) = out.debug_stats {
                let _ = stats_pub.publish(&StringMsg { data: text });
            }
        }
    })?;
    spin(node, pool)
}

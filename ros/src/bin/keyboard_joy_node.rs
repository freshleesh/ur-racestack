//! ROS 2 node for `unicorn_tools::stack_master::keyboard_joy`. Replaces
//! `stack_master/scripts/keyboard_joy_node.py`. Node name `keyboard_joy`.
//!
//! The original hooks keys through pynput. This reads Linux evdev devices instead, which also sees
//! keys in any window but needs read access to `/dev/input/event*` (the `input` group). Parameter
//! `keyboard_devices` (new) lists devices; otherwise every keyboard in `/proc/bus/input/devices`.

use futures::{executor::LocalPool, task::LocalSpawnExt};
use r2r::sensor_msgs::msg::Joy;
use r2r::QosProfile;
use std::fs::File;
use std::io::{ErrorKind, Read};
use std::os::unix::fs::OpenOptionsExt;
use std::time::Duration;
use unicorn_nodes::tools::{now_of, ros_clock, Params};
use unicorn_nodes::{spin, stamp_from, NodeResult};
use unicorn_tools::stack_master::keyboard_joy::{
    parse_evdev_event, KeyboardJoy, KeyboardJoyParams, EVDEV_EVENT_SIZE,
};
use unicorn_tools::stack_master::simple_mux::MuxFlavor;

const O_NONBLOCK: i32 = 0o4000;

fn keyboards() -> Vec<String> {
    let text = std::fs::read_to_string("/proc/bus/input/devices").unwrap_or_default();
    text.lines()
        .filter(|l| l.starts_with("H: Handlers=") && l.contains("kbd"))
        .filter_map(|l| l.split_whitespace().find(|w| w.starts_with("event")))
        .map(|e| format!("/dev/input/{e}"))
        .collect()
}

struct Device {
    file: File,
    partial: Vec<u8>,
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "keyboard_joy", "")?;
    let p = Params::of(&node);
    let logger = node.logger().to_owned();
    let paths = p.strings("keyboard_devices").unwrap_or_else(keyboards);
    let mut devices = Vec::new();
    for path in &paths {
        match std::fs::OpenOptions::new()
            .read(true)
            .custom_flags(O_NONBLOCK)
            .open(path)
        {
            Ok(file) => devices.push(Device {
                file,
                partial: Vec::new(),
            }),
            Err(e) => r2r::log_warn!(&logger, "cannot open {path}: {e}"),
        }
    }
    if devices.is_empty() {
        return Err(format!("no readable keyboard among {paths:?}; add the user to the input group or set keyboard_devices").into());
    }
    let fixes = KeyboardJoyParams {
        fix_keyboard_space: p.bool("fix_keyboard_space", false),
    };
    let clock = ros_clock(&mut node);
    let publisher = node.create_publisher::<Joy>(
        &p.string("joy_topic", "/joy_keyboard"),
        QosProfile::default(),
    )?;
    println!("=== Keyboard Joy Node ===");
    println!("  Up / Down   : Forward / Reverse (resets on release)");
    println!("  Left / Right: Steer left / right (resets on release)");
    println!("  Space       : Stop (speed and steering = 0)");
    println!("  H           : Human Drive mode");
    println!("  A           : Auto Drive mode");
    println!("  Ctrl+C      : Quit (in this terminal)");

    let pool = LocalPool::new();
    let mut timer = node.create_timer(Duration::from_millis(20))?;
    pool.spawner().spawn_local(async move {
        let mut state = KeyboardJoy::with_params(MuxFlavor::Unicorn, fixes);
        let mut buf = [0u8; EVDEV_EVENT_SIZE * 64];
        while timer.tick().await.is_ok() {
            for d in &mut devices {
                match d.file.read(&mut buf) {
                    Ok(n) => {
                        d.partial.extend_from_slice(&buf[..n]);
                        let whole = d.partial.len() / EVDEV_EVENT_SIZE * EVDEV_EVENT_SIZE;
                        for raw in d.partial[..whole].as_chunks::<EVDEV_EVENT_SIZE>().0 {
                            match parse_evdev_event(raw) {
                                Some((key, true)) => state.on_press(key),
                                Some((key, false)) => state.on_release(key),
                                None => {}
                            }
                        }
                        d.partial.drain(..whole);
                    }
                    Err(e) if e.kind() == ErrorKind::WouldBlock => {}
                    Err(e) => r2r::log_error!(&logger, "keyboard read failed: {e}"),
                }
            }
            let m = state.step();
            let mut msg = Joy {
                axes: m.axes.iter().map(|&a| a as f32).collect(),
                buttons: m.buttons.to_vec(),
                ..Default::default()
            };
            msg.header.stamp = now_of(&clock).map(stamp_from).unwrap_or_default();
            if let Err(e) = publisher.publish(&msg) {
                r2r::log_error!(&logger, "publish failed: {e}");
            }
        }
    })?;
    spin(node, pool)
}

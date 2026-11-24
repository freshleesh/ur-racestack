//! Keyboard to `sensor_msgs/Joy` (`stack_master/scripts/keyboard_joy_node.py`).
//!
//! The pynput listener is left to the node layer, which feeds key events here.

use super::simple_mux::MuxFlavor;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Key {
    Up,
    Down,
    Left,
    Right,
    Space,
    /// A printable key, as pynput's `key.char`.
    Char(char),
    Other,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Human,
    Auto,
}

/// One published `Joy`: `axes[1]` is speed, `axes[3]` steering, `buttons[4..6]` human and auto.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KeyboardJoyMsg {
    pub axes: [f64; 4],
    pub buttons: [i32; 6],
}

/// Behaviour fixes, all off by default.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KeyboardJoyParams {
    /// Space stops: zero while it is held, and arrows held when it was pressed need pressing again
    /// (`keyboard_joy_node.py:59`).
    pub fix_keyboard_space: bool,
}

#[derive(Debug, Clone)]
pub struct KeyboardJoy {
    params: KeyboardJoyParams,
    space_held: bool,
    flavor: MuxFlavor,
    speed: f64,
    steer: f64,
    mode: Mode,
    up: bool,
    down: bool,
    left: bool,
    right: bool,
    quit: bool,
}

impl KeyboardJoy {
    pub fn new(flavor: MuxFlavor) -> Self {
        Self::with_params(flavor, KeyboardJoyParams::default())
    }

    pub fn with_params(flavor: MuxFlavor, params: KeyboardJoyParams) -> Self {
        Self {
            params,
            space_held: false,
            flavor,
            speed: 0.0,
            steer: 0.0,
            mode: Mode::Human,
            up: false,
            down: false,
            left: false,
            right: false,
            quit: false,
        }
    }

    /// `creating_autonomous_car` raises `KeyboardInterrupt` on `q`; UNICORN removed that.
    pub fn quit_requested(&self) -> bool {
        self.quit
    }

    fn held(&mut self, key: Key) -> Option<&mut bool> {
        match key {
            Key::Up => Some(&mut self.up),
            Key::Down => Some(&mut self.down),
            Key::Left => Some(&mut self.left),
            Key::Right => Some(&mut self.right),
            _ => None,
        }
    }

    pub fn on_press(&mut self, key: Key) {
        if let Some(h) = self.held(key) {
            *h = true;
        }
        match key {
            Key::Space => {
                self.speed = 0.0;
                self.steer = 0.0;
                if self.params.fix_keyboard_space {
                    self.space_held = true;
                    self.up = false;
                    self.down = false;
                    self.left = false;
                    self.right = false;
                }
            }
            Key::Char(c) => match c.to_lowercase().next() {
                Some('h') => self.mode = Mode::Human,
                Some('a') => self.mode = Mode::Auto,
                Some('q') if self.flavor == MuxFlavor::CreatingAutonomousCar => self.quit = true,
                _ => {}
            },
            _ => {}
        }
    }

    pub fn on_release(&mut self, key: Key) {
        if key == Key::Space {
            self.space_held = false;
        }
        if let Some(h) = self.held(key) {
            *h = false;
        }
    }

    /// `_loop`, at 50 Hz. Recomputes from the held keys, which overwrites what Space set.
    pub fn step(&mut self) -> KeyboardJoyMsg {
        self.speed = if self.up {
            0.8
        } else if self.down {
            -0.8
        } else {
            0.0
        };
        self.steer = if self.left {
            1.0
        } else if self.right {
            -1.0
        } else {
            0.0
        };
        if self.space_held {
            self.speed = 0.0;
            self.steer = 0.0;
        }
        KeyboardJoyMsg {
            axes: [0.0, self.speed, 0.0, self.steer],
            buttons: [
                0,
                0,
                0,
                0,
                i32::from(self.mode == Mode::Human),
                i32::from(self.mode == Mode::Auto),
            ],
        }
    }
}

/// `struct input_event` on 64-bit Linux: two `i64` of time, `u16` type, `u16` code, `i32` value.
pub const EVDEV_EVENT_SIZE: usize = 24;

/// A key change read from a Linux `/dev/input/event*` device, where the node gets its keys in place
/// of pynput. Autorepeat (value 2) and non-key events yield `None`.
pub fn parse_evdev_event(raw: &[u8; EVDEV_EVENT_SIZE]) -> Option<(Key, bool)> {
    const EV_KEY: u16 = 1;
    let event_type = u16::from_ne_bytes([raw[16], raw[17]]);
    let code = u16::from_ne_bytes([raw[18], raw[19]]);
    let value = i32::from_ne_bytes([raw[20], raw[21], raw[22], raw[23]]);
    if event_type != EV_KEY || !(0..=1).contains(&value) {
        return None;
    }
    let key = match code {
        103 => Key::Up,
        108 => Key::Down,
        105 => Key::Left,
        106 => Key::Right,
        57 => Key::Space,
        35 => Key::Char('h'),
        30 => Key::Char('a'),
        16 => Key::Char('q'),
        _ => Key::Other,
    };
    Some((key, value == 1))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn event(kind: u16, code: u16, value: i32) -> [u8; EVDEV_EVENT_SIZE] {
        let mut r = [0u8; EVDEV_EVENT_SIZE];
        r[16..18].copy_from_slice(&kind.to_ne_bytes());
        r[18..20].copy_from_slice(&code.to_ne_bytes());
        r[20..24].copy_from_slice(&value.to_ne_bytes());
        r
    }

    #[test]
    fn space_stops_only_with_the_flag() {
        for (fix, moving_after_space) in [(false, 0.8), (true, 0.0)] {
            let mut k = KeyboardJoy::with_params(
                MuxFlavor::Unicorn,
                KeyboardJoyParams {
                    fix_keyboard_space: fix,
                },
            );
            k.on_press(Key::Up);
            k.on_press(Key::Left);
            assert_eq!(k.step().axes, [0.0, 0.8, 0.0, 1.0]);
            k.on_press(Key::Space);
            assert_eq!(
                k.step().axes[1],
                moving_after_space,
                "fix={fix} while Space is held"
            );
            k.on_release(Key::Space);
            assert_eq!(
                k.step().axes[1],
                moving_after_space,
                "fix={fix} after release, Up still down"
            );
            if fix {
                // Pressing again drives again, so Space is a stop and not a lock.
                k.on_press(Key::Up);
                assert_eq!(k.step().axes[1], 0.8);
            }
        }
    }

    #[test]
    fn evdev_events_map_to_keys() {
        assert_eq!(parse_evdev_event(&event(1, 103, 1)), Some((Key::Up, true)));
        assert_eq!(parse_evdev_event(&event(1, 103, 0)), Some((Key::Up, false)));
        assert_eq!(parse_evdev_event(&event(1, 103, 2)), None);
        assert_eq!(parse_evdev_event(&event(4, 103, 1)), None);
        assert_eq!(
            parse_evdev_event(&event(1, 35, 1)),
            Some((Key::Char('h'), true))
        );
        assert_eq!(
            parse_evdev_event(&event(1, 999, 1)),
            Some((Key::Other, true))
        );
    }
}

//! CRSF receiver to `sensor_msgs/Joy` (`sensor/elrs_joy/elrs_joy/elrs_joy_node.py`).
//!
//! Only the protocol parsing and the safety filters are here, driven by bytes and a clock. Nothing
//! has run against a real receiver: serial behaviour, timing and hardware are unverified.

use crate::numpy::py_round;
use serde_json::json;

pub const CRSF_SYNC: u8 = 0xC8;
pub const CRSF_FRAMETYPE_RC_CHANNELS: u8 = 0x16;
pub const CRSF_NUM_CHANNELS: usize = 16;
pub const CH_MIN: i32 = 100;
pub const CH_MAX: i32 = 1900;
pub const CH_MID: i32 = 992;
pub const NORM_MIN: i32 = 172;
pub const NORM_MAX: i32 = 1811;

#[derive(Debug, Clone, PartialEq)]
pub struct ElrsParams {
    pub port: String,
    pub baud_rate: i64,
    pub enable_crc: bool,
    pub frame_id: String,
    pub publish_rate: i64,
    pub num_axes: usize,
    pub num_buttons: usize,
    pub axes_joy_indices: Vec<usize>,
    pub axes_crsf_channels: Vec<usize>,
    pub button_joy_indices: Vec<usize>,
    pub button_crsf_channels: Vec<usize>,
    pub button_invert: Vec<i64>,
    pub button_threshold: i32,
    pub axes_invert: Vec<f64>,
    pub axes_cal_min: Vec<i32>,
    pub axes_cal_mid: Vec<i32>,
    pub axes_cal_max: Vec<i32>,
    pub deadzone: f64,
    pub failsafe_timeout: f64,
    pub debug_stats_hz: f64,
    pub settling_sec: f64,
    pub lb_pressed_max: i32,
    pub lb_idle_min: i32,
    pub lb_idle_max: i32,
    pub lb_released_min: i32,
    pub lb_debounce_frames: i64,
    pub a_debounce_frames: i64,
    pub rb_stability_frames: usize,
    pub rb_released_min: i32,
    pub rb_jerk_max: i32,
    /// Clear the published RB state on failsafe, so an RB held through a signal loss has to pass
    /// the rising guards after relink (`elrs_joy_node.py:486`). Default false.
    pub fix_elrs_relink: bool,
}

impl Default for ElrsParams {
    fn default() -> Self {
        Self {
            port: "/dev/ELRS_FT232".into(),
            baud_rate: 420_000,
            enable_crc: true,
            frame_id: "elrs_joy".into(),
            publish_rate: 100,
            num_axes: 8,
            num_buttons: 11,
            axes_joy_indices: vec![1, 3],
            axes_crsf_channels: vec![0, 2],
            button_joy_indices: vec![4, 5],
            button_crsf_channels: vec![5, 6],
            button_invert: vec![0, 0],
            button_threshold: 992,
            axes_invert: vec![1.0, 1.0],
            axes_cal_min: vec![172, 172],
            axes_cal_mid: vec![992, 992],
            axes_cal_max: vec![1811, 1811],
            deadzone: 0.05,
            failsafe_timeout: 0.5,
            debug_stats_hz: 1.0,
            settling_sec: 0.2,
            lb_pressed_max: 350,
            lb_idle_min: 700,
            lb_idle_max: 1300,
            lb_released_min: 1600,
            lb_debounce_frames: 5,
            a_debounce_frames: 5,
            rb_stability_frames: 10,
            rb_released_min: 992,
            rb_jerk_max: 200,
            fix_elrs_relink: false,
        }
    }
}

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum ElrsError {
    /// The original raises `IndexError` on the first publish with such a layout.
    #[error("{what} index {index} is outside 0..{limit}")]
    Layout {
        what: &'static str,
        index: usize,
        limit: usize,
    },
}

/// A published `sensor_msgs/Joy`. Values are `f64` here; the wire type is `float32`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Joy {
    pub stamp: f64,
    pub frame_id: String,
    pub axes: Vec<f64>,
    pub buttons: Vec<i32>,
}

/// `crsf_crc8`: polynomial 0xD5 over the type byte and payload.
pub fn crsf_crc8(data: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0xD5
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// Decodes the 11-bit channels with the original's bounds checks. A too-short payload yields
/// `CH_MID` for the missing channels, though callers reject those before getting here.
pub fn decode_channels(payload: &[u8]) -> [i32; CRSF_NUM_CHANNELS] {
    let mut out = [CH_MID; CRSF_NUM_CHANNELS];
    let mut bit_offset = 0usize;
    for ch in &mut out {
        let byte_offset = bit_offset / 8;
        let bit_shift = bit_offset % 8;
        if byte_offset + 1 < payload.len() {
            let mut value = u32::from(payload[byte_offset]) >> bit_shift;
            let from_first = 8 - bit_shift;
            if from_first < 11 {
                value |= u32::from(payload[byte_offset + 1]) << from_first;
                let from_second = 11 - from_first;
                if from_second > 8 && byte_offset + 2 < payload.len() {
                    value |= u32::from(payload[byte_offset + 2]) << (from_first + 8);
                }
            }
            *ch = (value & 0x7FF) as i32;
        }
        bit_offset += 11;
    }
    out
}

/// `validate_channels`: the range check kept behind the CRC.
pub fn validate_channels(c: &[i32; CRSF_NUM_CHANNELS]) -> bool {
    if c[..4].iter().any(|&v| !(CH_MIN..=CH_MAX).contains(&v)) {
        return false;
    }
    if c[..4].iter().all(|&v| v == c[0]) && !c[..4].iter().all(|&v| (v - CH_MID).abs() < 50) {
        return false;
    }
    true
}

/// Counters that reset every 10 s (`*_win`) or never (`*_total`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ElrsCounters {
    pub accept: u64,
    pub crc_reject: u64,
    pub range_reject: u64,
    pub total_accept: u64,
    pub total_crc_reject: u64,
    pub total_range_reject: u64,
    pub rb_block_stability_win: u64,
    pub rb_block_jerk_win: u64,
    pub rb_accept_win: u64,
    pub rb_block_stability_total: u64,
    pub rb_block_jerk_total: u64,
    pub rb_accept_total: u64,
}

/// What one `spin_once` published. The messages are read through [`ElrsJoy::joy`] and
/// [`ElrsJoy::failsafe_joy`], which keep their buffers across ticks.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SpinOutput {
    /// `joy` and `~/debug_channels` were published.
    pub published_joy: bool,
    /// The all-zero failsafe `joy` was published, after `published_joy` if both.
    pub published_failsafe: bool,
    /// The 10 s stats log lines, if due.
    pub stats_lines: Vec<String>,
    /// `~/debug_stats` JSON, if due.
    pub debug_stats: Option<String>,
}

#[derive(Debug, Clone)]
pub struct ElrsJoy {
    p: ElrsParams,
    pub channels: [i32; CRSF_NUM_CHANNELS],
    last_valid_time: f64,
    connected: bool,
    buffer: Vec<u8>,
    counters: ElrsCounters,
    last_stats_time: f64,
    last_crc_reject_t: Option<f64>,
    last_range_reject_t: Option<f64>,
    last_debug_stats_pub_t: f64,
    settling_until: f64,
    lb_state: i32,
    lb_pending: i32,
    lb_pending_count: i64,
    a_state: i32,
    a_pending_count: i64,
    rb_raw_history: Vec<i32>,
    prev_channels_jerk: Option<[i32; CRSF_NUM_CHANNELS]>,
    rb_published_state: i32,
    last_rb_block_t: Option<f64>,
    last_rb_block_reason: Option<&'static str>,
    joy: Joy,
    failsafe: Joy,
}

impl ElrsJoy {
    pub fn new(p: ElrsParams, now: f64) -> Result<Self, ElrsError> {
        let check = |what, idx: &[usize], limit: usize| match idx.iter().find(|&&i| i >= limit) {
            Some(&index) => Err(ElrsError::Layout { what, index, limit }),
            None => Ok(()),
        };
        let n_ax = p.axes_joy_indices.len().min(p.axes_crsf_channels.len());
        let n_bt = p.button_joy_indices.len().min(p.button_crsf_channels.len());
        check("axis", &p.axes_joy_indices[..n_ax], p.num_axes)?;
        check(
            "axis channel",
            &p.axes_crsf_channels[..n_ax],
            CRSF_NUM_CHANNELS,
        )?;
        check("button", &p.button_joy_indices[..n_bt], p.num_buttons)?;
        check(
            "button channel",
            &p.button_crsf_channels[..n_bt],
            CRSF_NUM_CHANNELS,
        )?;
        let blank = Joy {
            stamp: 0.0,
            frame_id: p.frame_id.clone(),
            axes: vec![0.0; p.num_axes],
            buttons: vec![0; p.num_buttons],
        };
        Ok(Self {
            channels: [CH_MID; CRSF_NUM_CHANNELS],
            last_valid_time: now,
            connected: false,
            buffer: Vec::with_capacity(1024),
            counters: ElrsCounters::default(),
            last_stats_time: now,
            last_crc_reject_t: None,
            last_range_reject_t: None,
            last_debug_stats_pub_t: 0.0,
            settling_until: 0.0,
            lb_state: 0,
            lb_pending: 0,
            lb_pending_count: 0,
            a_state: 0,
            a_pending_count: 0,
            rb_raw_history: Vec::with_capacity(p.rb_stability_frames + 1),
            prev_channels_jerk: None,
            rb_published_state: 0,
            last_rb_block_t: None,
            last_rb_block_reason: None,
            joy: blank.clone(),
            failsafe: blank,
            p,
        })
    }

    pub fn connected(&self) -> bool {
        self.connected
    }

    pub fn counters(&self) -> ElrsCounters {
        self.counters
    }

    /// Bytes waiting in the parser, as `len(self.buffer)`.
    pub fn buffered(&self) -> usize {
        self.buffer.len()
    }

    pub fn joy(&self) -> &Joy {
        &self.joy
    }

    pub fn failsafe_joy(&self) -> &Joy {
        &self.failsafe
    }

    /// `normalize_axis`.
    pub fn normalize_axis(&self, value: i32, cal_min: i32, cal_mid: i32, cal_max: i32) -> f64 {
        let span = if value >= cal_mid {
            cal_max - cal_mid
        } else {
            cal_mid - cal_min
        };
        let n = if span > 0 {
            f64::from(value - cal_mid) / f64::from(span)
        } else {
            0.0
        };
        let n = n.clamp(-1.0, 1.0);
        if n.abs() < self.p.deadzone {
            0.0
        } else {
            n
        }
    }

    /// `channel_to_button`.
    pub fn channel_to_button(&self, value: i32, invert: i64) -> i32 {
        let pressed = if invert != 0 {
            value > self.p.button_threshold
        } else {
            value < self.p.button_threshold
        };
        i32::from(pressed)
    }

    /// `parse_crsf_frame` after appending new bytes.
    pub fn feed(&mut self, data: &[u8], now: f64) {
        self.buffer.extend_from_slice(data);
        let mut head = 0usize;
        loop {
            let avail = self.buffer.len() - head;
            if avail <= 2 {
                break;
            }
            let Some(sync) = self.buffer[head..].iter().position(|&b| b == CRSF_SYNC) else {
                head = self.buffer.len();
                break;
            };
            head += sync;
            if self.buffer.len() - head < 3 {
                break;
            }
            let frame_length = usize::from(self.buffer[head + 1]);
            if !(2..=64).contains(&frame_length) {
                head += 1;
                continue;
            }
            let total = 2 + frame_length;
            if self.buffer.len() - head < total {
                break;
            }
            let frame_type = self.buffer[head + 2];
            let mut crc_ok = true;
            if self.p.enable_crc {
                let received = self.buffer[head + total - 1];
                if received != crsf_crc8(&self.buffer[head + 2..head + total - 1]) {
                    crc_ok = false;
                    self.counters.crc_reject += 1;
                    self.counters.total_crc_reject += 1;
                    self.last_crc_reject_t = Some(now);
                }
            }
            if crc_ok && frame_type == CRSF_FRAMETYPE_RC_CHANNELS {
                let (start, end) = (head + 3, head + total - 1);
                if self.parse_rc_channels(start, end, now) && !self.connected {
                    self.connected = true;
                    self.settling_until = now + self.p.settling_sec;
                }
            }
            head += total;
        }
        self.buffer.drain(..head);
        if self.buffer.len() > 512 {
            let cut = self.buffer.len() - 256;
            self.buffer.drain(..cut);
        }
    }

    fn parse_rc_channels(&mut self, start: usize, end: usize, now: f64) -> bool {
        let payload = &self.buffer[start..end];
        if payload.len() < 22 {
            return false;
        }
        let channels = decode_channels(payload);
        if validate_channels(&channels) {
            self.prev_channels_jerk = Some(self.channels);
            self.channels = channels;
            self.last_valid_time = now;
            self.counters.accept += 1;
            self.counters.total_accept += 1;
            true
        } else {
            self.counters.range_reject += 1;
            self.counters.total_range_reject += 1;
            self.last_range_reject_t = Some(now);
            false
        }
    }

    fn publish_joy(&mut self, now: f64) {
        self.joy.stamp = now;
        self.joy.axes.fill(0.0);
        self.joy.buttons.fill(0);
        for i in 0..self
            .p
            .axes_joy_indices
            .len()
            .min(self.p.axes_crsf_channels.len())
        {
            let sign = self.p.axes_invert.get(i).copied().unwrap_or(1.0);
            let cal_min = self.p.axes_cal_min.get(i).copied().unwrap_or(NORM_MIN);
            let cal_mid = self.p.axes_cal_mid.get(i).copied().unwrap_or(CH_MID);
            let cal_max = self.p.axes_cal_max.get(i).copied().unwrap_or(NORM_MAX);
            let value = self.channels[self.p.axes_crsf_channels[i]];
            let v = sign * self.normalize_axis(value, cal_min, cal_mid, cal_max);
            self.joy.axes[self.p.axes_joy_indices[i]] = v;
        }
        let mut rb_channel = None;
        for i in 0..self
            .p
            .button_joy_indices
            .len()
            .min(self.p.button_crsf_channels.len())
        {
            let inv = self.p.button_invert.get(i).copied().unwrap_or(0);
            let joy_idx = self.p.button_joy_indices[i];
            let raw = self.channels[self.p.button_crsf_channels[i]];
            let value = match joy_idx {
                4 => self.lb_filtered_button(raw, inv),
                0 => self.a_filtered_button(raw, inv),
                5 => self.rb_safe_filtered_button(raw, inv, now),
                _ => self.channel_to_button(raw, inv),
            };
            self.joy.buttons[joy_idx] = value;
            if joy_idx == 5 && rb_channel.is_none() {
                rb_channel = Some(self.p.button_crsf_channels[i]);
            }
        }
        if let Some(ch) = rb_channel {
            self.rb_raw_history.push(self.channels[ch]);
            if self.rb_raw_history.len() > self.p.rb_stability_frames {
                self.rb_raw_history.remove(0);
            }
        }
    }

    fn lb_filtered_button(&mut self, raw: i32, invert: i64) -> i32 {
        let p = &self.p;
        let candidate: Option<i32> = if invert != 0 {
            if raw >= p.lb_released_min {
                Some(1)
            } else if raw <= p.lb_pressed_max {
                Some(0)
            } else {
                None
            }
        } else if raw <= p.lb_pressed_max {
            Some(1)
        } else if (p.lb_idle_min..=p.lb_idle_max).contains(&raw) || raw >= p.lb_released_min {
            Some(0)
        } else {
            None
        };
        let Some(candidate) = candidate else {
            self.lb_pending_count = 0;
            return self.lb_state;
        };
        if candidate == self.lb_state {
            self.lb_pending_count = 0;
            return self.lb_state;
        }
        if self.lb_state == 1 && candidate == 0 {
            self.lb_state = 0;
            self.lb_pending_count = 0;
            return 0;
        }
        if candidate == self.lb_pending {
            self.lb_pending_count += 1;
        } else {
            self.lb_pending = candidate;
            self.lb_pending_count = 1;
        }
        if self.lb_pending_count >= self.p.lb_debounce_frames {
            self.lb_state = 1;
            self.lb_pending_count = 0;
        }
        self.lb_state
    }

    fn a_filtered_button(&mut self, raw: i32, invert: i64) -> i32 {
        let candidate = self.channel_to_button(raw, invert);
        if candidate == self.a_state {
            self.a_pending_count = 0;
            return self.a_state;
        }
        if self.a_state == 1 && candidate == 0 {
            self.a_state = 0;
            self.a_pending_count = 0;
            return 0;
        }
        self.a_pending_count += 1;
        if self.a_pending_count >= self.p.a_debounce_frames {
            self.a_state = 1;
            self.a_pending_count = 0;
        }
        self.a_state
    }

    fn rb_safe_filtered_button(&mut self, raw: i32, invert: i64, now: f64) -> i32 {
        let candidate = self.channel_to_button(raw, invert);
        if candidate == 0 {
            self.rb_published_state = 0;
            return 0;
        }
        if self.rb_published_state == 1 {
            return 1;
        }
        let stability_ok = self.rb_pre_stability_ok();
        let jerk_ok = self.rb_cross_channel_jerk_ok();
        if stability_ok && jerk_ok {
            self.counters.rb_accept_win += 1;
            self.counters.rb_accept_total += 1;
            self.rb_published_state = 1;
            return 1;
        }
        if !stability_ok {
            self.counters.rb_block_stability_win += 1;
            self.counters.rb_block_stability_total += 1;
        }
        if !jerk_ok {
            self.counters.rb_block_jerk_win += 1;
            self.counters.rb_block_jerk_total += 1;
        }
        self.last_rb_block_t = Some(now);
        self.last_rb_block_reason = Some(if stability_ok { "jerk" } else { "stability" });
        0
    }

    fn rb_pre_stability_ok(&self) -> bool {
        if self.rb_raw_history.len() < self.p.rb_stability_frames {
            return true;
        }
        self.rb_raw_history
            .iter()
            .all(|&v| v > self.p.rb_released_min)
    }

    fn rb_cross_channel_jerk_ok(&self) -> bool {
        let Some(prev) = &self.prev_channels_jerk else {
            return true;
        };
        (self.channels[0] - prev[0]).abs() <= self.p.rb_jerk_max
            && (self.channels[2] - prev[2]).abs() <= self.p.rb_jerk_max
    }

    fn check_failsafe(&mut self, now: f64) -> bool {
        if now - self.last_valid_time > self.p.failsafe_timeout && self.connected {
            self.connected = false;
            self.lb_state = 0;
            self.lb_pending = 0;
            self.lb_pending_count = 0;
            self.a_state = 0;
            self.a_pending_count = 0;
            if self.p.fix_elrs_relink {
                // The raw history stays: with RB held it fails the stability guard after relink.
                self.rb_published_state = 0;
            }
            self.failsafe.stamp = now;
            return true;
        }
        false
    }

    fn print_stats(&mut self, now: f64) -> Vec<String> {
        let mut lines = Vec::new();
        if now - self.last_stats_time > 10.0 {
            let c = &self.counters;
            let crc = if self.p.enable_crc { "ON" } else { "OFF" };
            let total_win = c.accept + c.crc_reject + c.range_reject;
            if total_win > 0 {
                let rate = 100.0 * c.accept as f64 / total_win as f64;
                lines.push(format!(
                    "CRSF 10s: {} acc, {} CRC-rej, {} range-rej ({rate:.1}% acc) [CRC={crc}]  TOTAL: {} acc, {} CRC-rej, {} range-rej",
                    c.accept, c.crc_reject, c.range_reject, c.total_accept, c.total_crc_reject, c.total_range_reject
                ));
                if c.rb_accept_win + c.rb_block_stability_win + c.rb_block_jerk_win > 0 {
                    lines.push(format!(
                        "RB 10s: {} accepted, {} blocked-stability, {} blocked-jerk  TOTAL: {} acc, {} block-stab, {} block-jerk",
                        c.rb_accept_win, c.rb_block_stability_win, c.rb_block_jerk_win, c.rb_accept_total, c.rb_block_stability_total, c.rb_block_jerk_total
                    ));
                }
            } else {
                lines.push(format!(
                    "CRSF 10s: no frames seen [CRC={crc}, port={}, baud={}, connected={}]",
                    self.p.port,
                    self.p.baud_rate,
                    if self.connected { "True" } else { "False" }
                ));
            }
            let c = &mut self.counters;
            c.accept = 0;
            c.crc_reject = 0;
            c.range_reject = 0;
            c.rb_accept_win = 0;
            c.rb_block_stability_win = 0;
            c.rb_block_jerk_win = 0;
            self.last_stats_time = now;
        }
        lines
    }

    fn debug_stats(&mut self, now: f64) -> Option<String> {
        let period = 1.0
            / if self.p.debug_stats_hz > 0.1 {
                self.p.debug_stats_hz
            } else {
                0.1
            };
        if now - self.last_debug_stats_pub_t < period {
            return None;
        }
        self.last_debug_stats_pub_t = now;
        let age = |t: Option<f64>| t.map(|t| py_round(now - t, 3));
        let c = &self.counters;
        let remaining = py_round(self.settling_until - now, 3);
        let d = json!({
            "t": py_round(now, 3),
            "connected": self.connected,
            "crc_enabled": self.p.enable_crc,
            "port": self.p.port,
            "baud": self.p.baud_rate,
            "window_10s": {"accepted": c.accept, "crc_rejected": c.crc_reject, "range_rejected": c.range_reject},
            "total": {"accepted": c.total_accept, "crc_rejected": c.total_crc_reject, "range_rejected": c.total_range_reject},
            "last_crc_reject_age_s": age(self.last_crc_reject_t),
            "last_range_reject_age_s": age(self.last_range_reject_t),
            "settling_remaining_s": if remaining > 0.0 { remaining } else { 0.0 },
            "rb_safety": {
                "stability_frames": self.p.rb_stability_frames,
                "released_min": self.p.rb_released_min,
                "jerk_max": self.p.rb_jerk_max,
                "history_len": self.rb_raw_history.len(),
                "rb_published_state": self.rb_published_state,
                "window_10s": {"rising_accepted": c.rb_accept_win, "blocked_stability": c.rb_block_stability_win, "blocked_jerk": c.rb_block_jerk_win},
                "total": {"rising_accepted": c.rb_accept_total, "blocked_stability": c.rb_block_stability_total, "blocked_jerk": c.rb_block_jerk_total},
                "last_block_reason": self.last_rb_block_reason,
                "last_block_age_s": age(self.last_rb_block_t),
            },
        });
        Some(d.to_string())
    }

    /// One `spin_once`, with the bytes the node read from the port this tick.
    pub fn spin_once(&mut self, data: &[u8], now: f64) -> SpinOutput {
        if !data.is_empty() {
            self.feed(data, now);
        }
        let mut out = SpinOutput::default();
        if self.connected && now >= self.settling_until {
            self.publish_joy(now);
            out.published_joy = true;
        }
        out.published_failsafe = self.check_failsafe(now);
        out.stats_lines = self.print_stats(now);
        out.debug_stats = self.debug_stats(now);
        out
    }

    /// The `except` path of `spin_once` on a serial error, before the reconnect loop.
    pub fn on_serial_error(&mut self) {
        self.connected = false;
        self.buffer.clear();
    }
}

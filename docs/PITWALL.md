# UR Pitwall

UR Pitwall is the Unicorn Racing race-engineering viewer. The stack runs on the car, and the viewer runs on a laptop over WiFi. The same window also replays:
- recordings made on the car;
- algorithm-zoo bench episodes, with several drivers overlaid.

![UR Pitwall live, overtake](../results/pitwall/live_1080p_overtake.png)

## What runs where

| Where | Process | Role |
|---|---|---|
| Car (or the sim container) | `pitwall_bridge` (ROS 2 node, `ros/src/bin/pitwall_bridge.rs`) | Reads ROS topics and serves telemetry over TCP (default `0.0.0.0:7400`). Optionally records the same stream to a `.urtel` file. Publishes nothing, except `/initialpose` when that command is explicitly enabled. |
| Laptop | `ur-pitwall` (native, `crates/ur-pitwall`) | Connects to the car, shows live data, sends guarded commands. Replays `.urtel` files. GPU-rendered (wgpu/Vulkan, glow fallback). |
| Anywhere | `ur-telemetry` (`crates/ur-telemetry`) | One library for message types, framing, recording files, the server and the client. The bridge, the viewer, the bench writer and the recorder all use it, so live data, car recordings and zoo replays share one format. |
| Bench host | `unicorn-bench --pitwall-dir DIR` | Writes one `.urtel` replay per episode. |

## Quick start

**Sim demo** (stack in Docker, viewer native on the host):

```bash
ros/view_race.sh overtake --demo     # = --pitwall --commands --no-rviz --respawn, 3600 s
```

`--respawn` sets the sim parameter `respawn_after_wall_crash`. It is off everywhere else, so benchmarks keep f110 semantics, where a wall crash leaves the car stuck.
- **How it triggers:** a wall collision arms it. Once the ego has stood still for `RESPAWN_TICKS` (1.5 s), the gym bridge respawns it on the nearest raceline point.
- **The opponent:** if the opponent is within 4 m of that point, it is moved 8 m ahead on the raceline. The external opponent is moved via `/goal_pose`.
- **Reporting:** both actions are reported on `/pitwall/events`.

- The opponent runs at 0.5× and the race lasts an hour.
- `--commands` enables the initial-pose command with the token `unicorn-demo` (`PITWALL_TOKEN` overrides it).
- To stop: press Ctrl-C, or `kill <script pid>` (the pid is printed). Every container and viewer started by the script is removed.
- Closing the viewer window does not stop the race. Start a viewer again with:

  ```bash
  target/unicorn-zoo/release/ur-pitwall --connect 127.0.0.1:7400 --token unicorn-demo
  ```

Other scenarios:
- `pass06` (0.6×), `opponent` (0.7×), `timetrial`.
- `--no-viewer` starts the bridge only; connect from another machine with `--connect <ip>`.
- `PITWALL_HOST=<lan-ip>` makes the local viewer connect by IP.
- `--record F` replaces the window with a headless recorder.

**On the car:**

```bash
ros2 run unicorn_nodes pitwall_bridge --ros-args \
  -p bind:=0.0.0.0:7400 -p map:=<map> -p ot_sectors_yaml:=<maps>/<map>/ot_sectors.yaml \
  -p record:=/home/<user>/runs/$(date +%F_%H%M).urtel        # optional
# add  -p token:=<secret> -p allow_commands:=initial_pose     only if you want the pose tool
```

`race_sim.launch.xml` launches the bridge when `pitwall:=true`. Its arguments are:

| Argument | Default |
|---|---|
| `pitwall_bind` | `0.0.0.0:7400` |
| `pitwall_token` | empty |
| `pitwall_commands` | empty (off) |
| `pitwall_record` | empty (off) |

**On the laptop:**

```bash
ur-pitwall --connect 192.168.1.20                  # :7400 by default
ur-pitwall --connect 192.168.1.20 --token <secret> --record session.urtel --follow
```

**Replay:**

```bash
ur-pitwall /path/to/car_recording.urtel                        # an on-car recording
ur-pitwall results/pitwall/replay/static_obs3__f__*.urtel      # several bench drivers, overlaid
unicorn-bench --drivers mppi,mpc_obs --driver 'unicorn:{"ot_sectors":"all"}' \
  --scenarios static:3,opp0.5 --seeds 1 --pitwall-dir results/pitwall/replay
```

Replay options:
- `--seek S` starts at S seconds.
- `--play` starts playing, `--speed X` sets the playback speed.
- `--focus N` picks the focused run.
- `--follow` makes the map follow the focused car.

Space toggles play.

First-version JSON-lines files (`*.jsonl`) still open.

**Headless tools** (same binary):

| Command | Does |
|---|---|
| `ur-pitwall record --connect HOST --out F.urtel [--seconds N] [--log-every S]` | Records the stream and logs link quality: rx kB/s, rtt, frame age p50/p95/max, the car-side sent/dropped counts. |
| `ur-pitwall pose --connect HOST --token T --pose X,Y,YAW` | Sends one initial pose and prints the car's answer. |
| `ur-pitwall info FILE...` | Summarises a recording: laps, passes, first close approach, state shares, avoidance-spline share, command acks. |

**Common viewer options:**

| Option | Does |
|---|---|
| `--renderer wgpu\|glow` | Picks the renderer. |
| `--size WxH` | Sets the window size. |
| `--mu μ` | Sets the G-G friction circle. Defaults: 1.0 live, 1.0489 for bench files. |
| `--shot DELAY OUT.ppm [--exit]` | Saves a screenshot after DELAY seconds, optionally exiting afterwards. |
| `--perf` | Logs every 10 s: frame interval p50/p99/max, and p99/max CPU time per section (pump, aggregates, header, plots, map+cards, whole ui, whole frame incl. tessellation). |
| `PITWALL_NOVSYNC=1`, `PITWALL_FRAMESTATS=1` | Uncapped frame-time measurement. |

## Zoo drivers live (`--driver next`)

`ros/view_race.sh <scenario> --driver next` (any zoo driver name works) runs `ros/src/bin/zoo_driver.rs` instead of the stack's perception, state machine, planners, prediction and controller. The launch argument is `use_zoo_driver:=true zoo_driver:=next`. The sim, opponent, mux, base system and bridge are unchanged.

**Inputs.** The node uses only public API (`unicorn_next::build`, then `unicorn_zoo::Driver`) and feeds the driver what the bench feeds it:
- `/car_state/odom`;
- Frenet coordinates from the map's IQP raceline;
- `/scan`, on which the driver runs its own detector;
- `SIM/dynamics.yaml` and the map as the prior;
- the applied steering.

**Outputs.**
- The command goes on `/vesc/high_level/ackermann_cmd`, behind the same mux.
- Telemetry:
  - mode-only state and planned path on `/behavior_strategy`;
  - filter backup on `/planner/recovery/wpnts`;
  - predicted opponent on `/opponent_prediction/obstacles_pred`;
  - planned roll-out on `/pitwall/ego_pred`;
  - detections on `/tracking/obstacles_raw`;
  - filter events on `/pitwall/events`;
  - metrics on `/pitwall/metrics`.

**Live results vs the bench** on f_ot (`results/pitwall/live/next_*`, bench summary `next_bench_f_ot_summary.md`):

| | live overtake 0.5× (240 s) | bench opp 0.5 (3 seeds × 5 laps) | live pass06 0.6× (240 s) | bench opp 0.6 |
|---|---|---|---|---|
| Laps | 13, typical 14.5–15.1 s, best 14.50 | mean 16.0 ± 1.4, best 14.60 | 6, best 14.45 | mean 15.9 ± 1.9, best 14.66 |
| Passes | 8 (lapping the 0.5× car every ~26 s) | 1 per run | 3 | 0.67 per run |
| Contacts / crashes | 0 | 0 | 1 wall crash at 161 s, during a safety-filter override; stuck with respawn off | 1 car contact in 3 runs |

- Lap pace live matches the bench (best 14.5 vs 14.6 s).
- The "LOST" right after the start of every live run is the scenario spawning the opponent 25 m ahead onto the already-moving ego, not a real pass.
- The pass06 wall crash is a real finding for racing-next. The bench crash at 0.6 was a car contact, not a wall.
- The `--demo` mode recovers from it with the opt-in respawn.

## Network, ports and firewall

| Item | Detail |
|---|---|
| Port | TCP 7400 inbound on the car, nothing else. No UDP, no multicast, and no ROS/DDS traffic has to cross the WiFi; keep DDS on the car, e.g. `ROS_LOCALHOST_ONLY=1` or a private domain. |
| Car firewall (ufw) | `sudo ufw allow from 192.168.1.0/24 to any port 7400 proto tcp` (your team subnet). |
| Laptop firewall | Outgoing only; nothing to open. |
| Bind address | `bind` parameter. Use the WiFi interface address (e.g. `192.168.1.20:7400`) to serve only that network, or `127.0.0.1:7400` plus an SSH tunnel (`ssh -L 7400:localhost:7400 car`) to serve nothing on the network at all. |
| Viewers | Up to `max_clients` (8). Each connects, disconnects and reconnects independently. The viewer reconnects by itself every second, so the car may boot after the laptop. |
| Clock | Frames carry the car's clock. The viewer pings once a second and estimates the round-trip time and the car-minus-laptop clock offset (NTP style). Its frame age is laptop-now plus offset minus the frame's car time. No clock synchronisation is needed. Plots use car time. |

**Bandwidth, measured** in the sim (direct by LAN IP, two cars):
- 15–22 kB/s, against a target of under 300 kB/s.
- Car frames go out at about 40 Hz. That is the odometry rate, under the 50 Hz cap.
- Stack and obstacle frames go out at 10 Hz.
- The optional scan (`scan_hz`, 180 beams × 2 bytes) adds about 4 kB/s at 10 Hz.

### Bad WiFi: latest-wins plus credit flow control

Every viewer has one latest-wins slot per channel on the car:
- car state per car;
- stack per car;
- obstacles per car;
- scan;
- statics (meta, track, map).

A new frame replaces an unsent one, and that counts as a drop. Events, acks and pongs go through a small bounded FIFO. The socket send buffer is small (32 KiB requested).

**Why credit flow control was needed.** Latest-wins alone was not enough, and the first sim test showed it. TCP acknowledges data as soon as it is in the receiver's kernel buffer. Those buffers autotune to megabytes, so on a link slower than the stream the car kept writing into them. The lag grew without bound (16 s and still climbing after 110 s) and nothing was dropped.

**How it works now.**
- The viewer reports the bytes it has actually read (`Credit`) every 20 ms.
- The car keeps at most 16 KiB unacknowledged per viewer.
- While that window is full, frames wait in the slots and newer ones replace them.
- Lag is therefore bounded by about window ÷ link rate.

Sim test: `ros/pitwall_netem_proxy.py` is a userspace "bad WiFi" TCP relay. It adds delay and jitter, caps the bandwidth on the read side and injects outages. The containers have no `tc`, and the proxy needs no root. Measured with `ur-pitwall record` (5–10 s windows; logs in `results/pitwall/live/link_run*.log`):

| Link | rx | Frame age (car→viewer) | Car-side drops |
|---|---|---|---|
| Direct, by IP 192.168.10.9 | 15–18 kB/s | p50 13 ms, p95 24 ms | 0 % |
| 80 ± 30 ms, 400 kbit/s, 2 s outage every 30 s | 16–23 kB/s | steady p50 90–130 ms, p95 ≤ 160 ms; ≤ 2.2 s during an outage, recovered within the next 5 s | 2–6 % (outages) |
| 80 ± 30 ms, **120 kbit/s** (below the ~150 kbit/s stream), *before* credit flow control | 14–16 kB/s | p50 2 → 15 s, **growing** | 0 % |
| Same link, *with* credit flow control | 14–16 kB/s | p50 0.52–0.60 s, max ≤ 0.93 s, **flat** | 18–37 % |

**The bridge never blocks the stack.**
- `publish()` does the rate check, encodes once and pushes into the slots: short mutex sections, no I/O.
- Sockets are written by one thread per viewer at nice +10.
- The recording is written by its own thread through a bounded channel; if it is full, the frame is dropped from the recording and counted.
- Memory is bounded: one slot per channel per viewer, a FIFO of 256, a recording queue of 8192 frames, and at most 8 viewers.
- A viewer whose socket accepts nothing for 3 s is disconnected.

## Commands and safety

The bridge is read-only except for one allowlisted, guarded command channel. The only command is `SetInitialPose { x, y, yaw, cov }`, which is RViz's "2D Pose Estimate".

**Publishing**
- It is published as `geometry_msgs/PoseWithCovarianceStamped` on `/initialpose`, frame `map`.
- Covariance diagonal entries [0], [7] and [35]; the viewer sends 0.25 m², 0.25 m² and 0.0685 rad² (0.5 m, 15°), like RViz's tool.
- QoS is reliable with depth 1, which matches both subscribers:
  - the Rust `particle_filter` (`ros/src/bin/particle_filter.rs`, `/initialpose`, keep-last 1 → `initialize_pose(x, y, yaw)`);
  - the original stack's particle filter (`/initialpose`, best effort).

**Off by default**
- The publisher is only created when `allow_commands` contains `initial_pose`.
- Otherwise every command is answered "not enabled on the car".

**Authentication**
- The car is configured with a shared `token`; the viewer sends it in its hello.
- Commands from unauthenticated viewers are rejected.
- With no token configured, no viewer can authenticate, so commands stay off even when allowlisted.
- Telemetry is open by default; it is read-only and on your team network. `telemetry_needs_token: true` makes telemetry require the token as well.
- The token is sent in clear over TCP: it guards against mistakes and stray laptops, not against an attacker on the WiFi. Use an SSH tunnel or a private network when that matters.

**Motion interlock**
- `SetInitialPose` is refused while the car's speed (from `/car_state/odom`) is above `initial_pose_max_speed` (0.3 m/s), or before any odometry has arrived.

**Ack, log and recording**
- Every command gets an ack or nack with a reason. The viewer shows it in a result card on the map.
- Every command and its result goes to the bridge log, as a `command` event to all viewers, and into the car-side recording (`ur-pitwall info` lists them).

**Viewer UX**
1. Click **INITIAL POSE** in the map toolbar.
2. Press on the map at the car's position and drag towards its heading. A yellow arrow follows the pointer; Esc cancels.
3. Confirm in the card ("Send initial pose to the car? x / y / yaw — SEND TO CAR / Cancel").
4. The result card shows ACCEPTED or REJECTED with the car's message.
5. One second after an accepted command, the card shows the localisation jump: the distance and heading between the ego pose just before sending and the pose after. The map shows the old pose as a faint chevron, a dashed line to the new pose, and the requested arrow.

**Deliberately out of scope:** there are no drive, speed, throttle, steering, state-machine, mode or parameter commands, and none will be added. Pitwall must never be able to move the car.

**Verified in the sim** (`results/pitwall/live/commands_test.txt`):

| Request | Result |
|---|---|
| No token | REJECTED "not authenticated (wrong or missing token)" |
| Wrong token | REJECTED, same message |
| Right token, car stopped during start-up | ACCEPTED "published /initialpose x=0.50 y=1.25 yaw=-40.1°" |
| Right token, car at 1.36 m/s | REJECTED "car is moving (1.36 m/s > 0.30 m/s): stop it first" |
| Token, commands not enabled | REJECTED "not enabled on the car" (unit test) |

- `ros2 topic echo /initialpose` inside the stack container shows `frame_id: map`, `position (0.5, 1.25)` and `orientation z = −0.3429, w = 0.9394` (yaw −0.7 rad), with covariance [0] = 0.25, [7] = 0.25 and [35] = 0.0685.
- **Localisation in the sim:** `race_sim` runs no localisation node. The ego pose is ground-truth odometry from the gym bridge, and the gym's own `/initialpose` is remapped to `/sim/initialpose`. A pose sent from Pitwall is therefore published correctly but nothing re-localises, and the viewer shows a 0.00 m jump (`results/pitwall/live_pose_accepted.png`).
- The Rust particle filter needs a `/map_server/map` service, which `race_sim` does not provide, so it was not run here. On the car the particle filter subscribes to exactly this topic and type.

## Architecture

```
 car / sim container                                         laptop
 ┌───────────────────────────────────────────┐   TCP 7400   ┌──────────────────────────────┐
 │ ROS topics ─► pitwall_bridge (r2r)        │ ◄─ Hello ─── │ ur-pitwall                   │
 │               │ publish() rate-limit,     │ ─ frames ──► │  client thread (reconnect,   │
 │               │ encode once               │ ◄─ Credit ── │  ping, credit) ─► Store ─► UI│
 │               ▼                           │ ◄─ Command ─ │                              │
 │   ur_telemetry::server                    │ ─── Ack ───► │                              │
 │    per viewer: slots + FIFO, writer thr.  │              └──────────────────────────────┘
 │    recorder thread ─► pitwall_car.urtel   │   files: ur-pitwall FILE.urtel (same frames)
 │    /initialpose (only if enabled)         │   bench: unicorn-bench --pitwall-dir ─► *.urtel
 └───────────────────────────────────────────┘
```

### Protocol (`crates/ur-telemetry`)

**Framing**
- Every frame is postcard (compact binary serde) prefixed by its length as `u32` little-endian.
- `PROTOCOL_VERSION = 1`. A recording file is `URTEL\0` plus the version (`u16` LE), followed by the same frames.

**Handshake**
- The viewer sends `ClientMsg::Hello { version, client, token }`.
- The car answers `Msg::Hello { version, accepted, reason, car, commands, authenticated, server_t }`.
- A version mismatch, a missing telemetry token or too many viewers gets `accepted: false` with the reason, then the connection closes.
- Then the car sends the statics (meta, track, map), followed by the stream.

**Car → viewer (`Msg`)**

| Message | Rate (default cap) | Content |
|---|---|---|
| `Meta` | on change | source, label, info (JSON text) |
| `Track` | on change | raceline `[x, y, s, v]`, left/right bounds, length, `sectors {s0, s1, kind, flag}`, scenario boxes |
| `Map` | on change | occupancy grid, run-length encoded (600×600 f_ot map → 1827 runs) |
| `Car` (`CarState`) | 50 Hz per car | t, x, y, yaw, vx, vy, r, ax, ay, steer, cmd_steer, cmd_speed, target_speed, s, d |
| `Stack` (`StackState`) | 10 Hz | state, local path `[x, y, v]`, avoidance and recovery splines, opponent prediction, controller prediction |
| `Obstacles` | 10 Hz | `[x, y, size, static]` |
| `Scan` | off (`scan_hz`) | downsampled ranges in mm |
| `Event` | queued | lap (with lap time), collision, command, info |
| `Ack` | queued | command id, ok, message |
| `Pong`, `Stats` | 1 Hz | clock offset and rtt; sent, dropped and bytes/s for this viewer |
| `Metrics` | 10 Hz per car | named scalars `[(name, value)]` (driver internals, e.g. filter amount, μ estimate). Appended last to `Msg`, so older files still read; stored per car, not plotted yet |

**Viewer → car (`ClientMsg`):** `Hello`, `Ping`, `Credit(bytes read)`, `Command { id, cmd }`.

**g-forces:** body-frame `ax = dvx/dt − vy·r` and `ay = dvy/dt + vx·r` from odometry, low-pass filtered (τ = 0.1 s on the car, 0.05 s in the bench). The sim has no IMU.

### Bridge topics

| Topic | Use |
|---|---|
| `/car_state/odom`, `/car_state/odom_frenet` | ego pose, velocities, s/d |
| `/opp_racecar/odom`, `/opp_drive` | opponent pose and command (s/d from the raceline) |
| `/vesc/high_level/ackermann_cmd`, `/vesc/ackermann_cmd` | controller command, applied steering |
| `/behavior_strategy` | state machine state, local path (target speed at the car) |
| `/planner/avoidance/otwpnts`, `/planner/avoidance/static_otwpnts` | avoidance splines |
| `/planner/recovery/wpnts` | recovery spline |
| `/tracking/obstacles`, `/opponent_prediction/obstacles_pred` | detections, prediction |
| `/global_waypoints` + `ot_sectors_yaml` | track and OT sectors |
| `/map` (latched) | occupancy map |
| `/lap_data`, `/pitwall/events` | laps, collisions |
| `/scan` (only if `scan_hz` > 0) | scan |

**Parameters:** `bind`, `car`, `token`, `telemetry_needs_token`, `allow_commands`, `initial_pose_max_speed`, `max_clients`, `car_hz`, `stack_hz`, `obstacles_hz`, `scan_hz`, `scan_beams`, `scan_topic`, `record`, `ot_sectors_yaml`, `map`.

### Viewer (`crates/ur-pitwall`)

| File | Contents |
|---|---|
| `source.rs` | `Source::{Replay, Live}`. Live wraps `ur_telemetry::client` and optionally records what it receives. |
| `store.rs` | Runs, cars and their frames (with unwrapped distance), stack, obstacles, events, acks. Race maths: wrapped Frenet gap, pass detection, interval in seconds, lap profile, Δ to best, mini-sectors. Pass detection uses gap sign flips while within 10 m, with 0.3 m hysteresis; the side is forgotten when the cars separate, so lapping is not "lost". The interval is how long ago the leader was where the follower is now. Every run is shown relative to its own start, so bench episodes overlay. |
| `theme.rs` | Design tokens, fonts, caption, card, pill and chip helpers, state colours, speed ramp. |
| `map.rs` | Track map: cached meshes, pan, zoom, follow, fit, chips, colour bar, layers, the initial-pose tool. |
| `cards.rs` | Timing, speed, gap and G-G cards. |
| `plots.rs` | Custom charts: hairline grid, ≤ 4 gridlines, faint 10 px labels, min/max decimation per pixel column, shared cursor and hover, empty states. Also the state strip. |
| `app.rs` | Layout, header, transport, plot grid, command bookkeeping, screenshot hook, frame stats. |
| `main.rs` | CLI; renderer choice (wgpu then glow); `record`, `pose` and `info` subcommands. |

## Design

**Brand**
- Unicorn Racing navy and royal blue.
- The logo variants for dark backgrounds are generated by `assets/brand/make_variants.py` from the untouched `unicorn_racing_logo.png`. The white background is un-mixed per pixel against the two brand inks, navy becomes white and royal blue becomes light blue `#8FA6FF`.
- The variants are the full lockup, the emblem (header), the wordmark, a 256 px app icon, and raw RGBA embeds.
- Window title: "UR Pitwall — Unicorn Racing", with the app icon.

**Tokens** (`theme.rs`)

| Token | Value |
|---|---|
| bg | `#000F33` |
| card | `#001A53` |
| card-raised | `#0A2766` |
| hairline | `#1E3A7A` |
| text / muted / faint | `#FFFFFF` / `#9FB0D6` / `#5E73A8` |
| accent | `#354EA3` |
| ego / accent-bright | `#6E8BFF` |
| opponent | `#FF9F43` |
| target (dashed) | `#FFD166` |
| good / bad | `#2ED47A` / `#FF5C6C` |
| purple-best | `#B26BFF` |

- State colours appear only as pills, edge bars and the thin state strip: GB_TRACK green, TRAILING yellow, OVERTAKE purple, RECOVERY orange, ATTACK blue, other muted.
- The speed trail uses plasma 0.35–1.0 (monotonic lightness, colour-blind safe, visible on navy).
- Card radius 10, pills fully rounded, spacing 8/12/16/24.

**Fonts** (bundled with `include_bytes!`, SIL OFL 1.1; licences in `assets/fonts/OFL-*.txt`)

| Font | Used for |
|---|---|
| Inter Regular / SemiBold | UI text; 11 px uppercase captions with +8 % tracking |
| Titillium Web SemiBold / Bold | header ("UR PITWALL", 18 px, +12 % tracking), state pill, LAP / POS |
| JetBrains Mono SemiBold | every changing number (lap time 26–40 px, speed, Δ, gap, axes), so digits never jitter |

The spec suggested Titillium for big readouts. Titillium's digits are proportional, so the readouts use the mono face and Titillium carries the labels.

**Layout**

- Header (56 px):
  - left: logo and wordmark;
  - centre: session chip (`LIVE · f_ot · mm:ss`, or `REPLAY · 4 drivers · mm:ss` plus clickable driver chips);
  - right: link chip (`● host · rtt · age · drop % · kB/s`, dot green / yellow / red by frame age, hover for commands and auth) and the GPU in faint text.
- Replay transport: play/pause, speed segmented control, clock, and a scrubber with state-coloured segments and lap ticks.
- Map: 62 % of the width.
  - Track surface card-raised with a soft hairline glow.
  - Dashed faint raceline, purple OT bands, red/white kerb ticks at sector ends, chequered start line.
  - Occupancy-map wall edges (live).
  - Chevrons (1.2× car size, at least 16 px).
  - Name and speed chips placed to avoid each other, with leader lines.
  - Speed-gradient trail, colour bar, legend, and the toolbar (FOLLOW, FIT, +, −, LAYERS, INITIAL POSE).
- Right column (38 %): Timing, Speed, Gap and G-G cards. When the height is short (1080p minus panels, 1366×768) it splits into two sub-columns.
  - Timing: state pill, lap and position, lap time, Δ best (green or red), last and best, and 12 mini-sectors (purple = session best, green = personal best, yellow = slower, muted = no reference yet).
  - Speed: big readout with a km/h | m/s toggle, CMD and TARGET, and a bar gauge with a target tick.
  - Gap: interval in seconds (AHEAD green / BEHIND yellow), metres, PASSES and LOST chips, or "no opponent".
  - G-G: μg circle plus 0.5 and 1.0 g rings, a fading 3 s trail, a white dot with an ego glow, and lap peaks as LAT L / LAT R / ACC / BRK at the edges.
- Crashes are impossible to miss:
  - A red marker (teal for a respawn) in every time plot, on the state strip and on the replay scrubber.
  - A crash counter in the session chip (`LIVE · f_ot · 12:31 · 1 crash`).
  - A banner over the timing card's state row: `CRASH – wall` / `– opponent` and `RESPAWNED on the raceline` (6 s each), or `STOPPED nnn s · after a wall crash` (or `· no crash reported`) when the car has stood still for more than 3 s after it was driving.
- Driver internals (unicorn-next replays; anything that sends `Msg::Metrics` and `filter` events):
  - **Driver metrics card.** It replaces the acceleration card when the run has metrics, and is hidden otherwise, so old files are unchanged; acceleration stays in the G-G card. Clickable chips list every metric name in the file; the defaults are `filter_amount`, `gap_to_opp_m` and `d_target`. Each selected metric gets a sparkline row with its own grid-snapped scale and its value at the cursor in a fixed-width slot.
  - **Safety-filter events** are pink markers in every plot, on the scrubber and on the state strip, and appear in the Events card (latest laps, passes, crashes, respawns, filter interventions, commands).
  - **On the map:** while the filter is active (mode `…|FILTER`, `filter_amount` > 0.01, or a filter event < 1 s old), a SAFETY FILTER chip shows and the planned / recovery paths are highlighted.
  - **State strings** such as `NEXT|FILTER dv=1.2 ds=0.05` are reduced to their mode (`NEXT|FILTER`) in the pill and strip, so the numbers cannot flicker or fragment them.
  - All of this is cached: metric names are tracked incrementally, and events are sorted once per change and cut at the cursor at 4 Hz.
  - `crates/ur-telemetry/examples/synth_metrics.rs` writes a SYNTHETIC test file from any bench replay (`results/pitwall/replay/SYNTHETIC_metrics_demo.urtel`).
- Bottom band (30 % of the height): a 3×2 grid of plot cards with the legend chips in the caption row.
  - Plots: speed (ego, target, opponent or other runs), speed over lap distance (this lap vs best), steering, acceleration in g, gap with pass/lost markers, and the state machine.
  - Live time axis: −20 s … now. Replay: mm:ss around the cursor.
  - Below 1500 px wide it becomes 2 scrollable columns.

## Rendering

- The viewer runs natively on the host.
- It uses eframe's **wgpu** backend first, with power preference HighPerformance and Vulkan on Linux, then falls back to **glow** (OpenGL) if wgpu fails. `--renderer glow` forces glow.
- The chosen adapter is logged at start and shown in the header (full line on hover).
- On this machine every run logged `[pitwall] renderer Wgpu: NVIDIA GeForce RTX 4080 SUPER · Vulkan · 580.178.04`. That is the NVIDIA adapter, not llvmpipe or lavapipe.

**Static geometry is not re-tessellated each frame.**
- The track surface and glow, OT bands, borders, the dashed raceline, kerbs, the chequered line and boxes are built once into world-space meshes.
- Per frame they are only transformed (`Mesh::transform`). They are rebuilt only when the track changes or the zoom crosses half an octave, which keeps 1 px lines at 1 px.
- The occupancy map is a texture built once.
- Whole-history aggregates (passes, mini-sector bests) are refreshed every 0.25 s of session time.

**Frame time at 1080p.**
- Uncapped (window maximised on the 1920×1080 desktop = 1854×1011, 4-driver replay playing, `PITWALL_NOVSYNC=1 PITWALL_FRAMESTATS=1`): 1.0–1.5 ms per frame (670–960 fps).
- With vsync (default), 60 fps.

**Live stutter (fixed).** The user saw a hitch about every second in a long live session. `--perf` on a 10-minute session (52k car frames) showed why:
- The whole-history aggregates were rebuilt 4× per second: pass detection over the full gap history, and mini-sector bests over all laps. Each rebuild cost up to 17 ms.
- The state strip and the scrubber rebuilt their segments from the whole stack history every frame (up to 19 ms).
- The viewer-side recording was flushed every frame.

The fix:
- **Pass detection:** an incremental `PassTracker` that appends only new frames and resets on a seek.
- **Mini-sector bests:** recomputed only when a lap completes; only the current lap is scanned.
- **State strip:** windowed to the visible range.
- **Scrubber:** segments cached.
- **Recording:** flushed once a second.

UI CPU went from p99 10–13 ms (max 31) to p99 2.0–2.5 ms on the same 10-minute replay, and the aggregates from up to 17 ms to about 0.1 ms.

**Live after the fix** (`results/pitwall/live/perf_viewer_10min_stutterfix.log`, 61 windows of 10 s over 10 minutes):
- UI CPU p99 had a median of 1.6 ms. Whole frame on the CPU, including tessellation and paint, was p99 3–4 ms with max about 5.6 ms (measured after adding that metric).
- Frame intervals had p50 16.6 ms, p99 median 23 ms and max median 29.5 ms.
- During a 2-minute stretch of external load (load average about 63 on 32 cores from other users' jobs), every section, including trivial ones, slowed down 5–10× at once, and single frames reached up to 221 ms. That is CPU contention, not the viewer.
- At normal load, the interval max is 22–27 ms per 10 s window. The glow renderer shows the same pattern (p99 about 21 ms, max about 22–25 ms) with 4 ms frame CPU, so the remaining jitter is vsync/compositor pacing on this machine, not the app.
- The < 25 ms frame-interval target is met in most low-load windows but not all. The app's own frame CPU stays under 6 ms.

**Header numbers.**
- The link state is a dot: green < 50 ms, yellow < 150 ms, red ≥ 150 ms or disconnected, from the p95 frame age over the last second.
- Next to it, a muted p95 value in a fixed-width tabular slot, refreshed twice a second. The full breakdown is in the tooltip: age p50/p95, rtt, drop %, rx kB/s, commands.
- The GPU line shows only the name and backend; frame-time stats are in its tooltip.
- Primary readouts (speed, CMD/TARGET, gap, Δ best, lap time, G-G peaks, car chips) update at frame rate in fixed-width tabular slots, so the layout never moves.
- Auto-scaled plot axes snap to whole grid steps, so their labels change only when the data crosses a step.

## Dependencies and licences

| Crate | Licence | Notes |
|---|---|---|
| eframe / egui 0.37 | MIT OR Apache-2.0 | features `wgpu`, `glow`, `x11`, `default_fonts`; no wayland |
| wgpu 30 (via eframe) | MIT OR Apache-2.0 | |
| postcard 1 (+ cobs) | MIT OR Apache-2.0 | `default-features = false, features = ["use-std"]` |
| libc | MIT OR Apache-2.0 | `SO_SNDBUF`, thread priority |
| Inter, Titillium Web, JetBrains Mono | SIL OFL 1.1 | `assets/fonts/` |

- The 293 packages in the viewer and telemetry trees are all permissive: MIT, Apache-2.0, BSD, Zlib, ISC, Unlicense or Unicode. Dual-licensed "or GPL/LGPL" crates are used under MIT/Apache.
- egui_plot is no longer used; the charts are custom.

**Feature unification** (`cargo tree -e features`, resolved features of every package shared with the rest of the workspace):
- With and without `ur-pitwall`: 7 shared packages gain features. They are bytemuck (derive), hashbrown (default-hasher, allocator-api2, inline-more), log (std), smallvec (const_generics, union), and rustix/linux-raw-sys (more syscalls). None of them affect numerics.
- With and without `ur-telemetry` + `unicorn-bench`: only `syn` gains `full` (a proc-macro).
- serde_json is unchanged; `float_roundtrip` was already on workspace-wide.
- `cargo test --release --workspace` passes, race pinned hashes included.

## Overtaking on ROS: what the data shows

**Earlier 200 s runs** (`results/pitwall/live/*.jsonl`, f_ot, lane_change; analysis `ros/pitwall_overtake_report.py`):

| Opponent scale | 0.5 | 0.6 | 0.7 |
|---|---|---|---|
| First within 3 m behind | 42.9 s | 48.0 s | yes |
| First pass at | **98.6 s** | **156.0 s** | **never** |
| Time from close to pass | 55.7 s | 107.9 s | – |
| Further passes (lapping) | 137.4 s, 181.2 s | 209.5 s | – |
| OVERTAKE entries | 15 | 29 | 50 |
| Time with an avoidance spline | 14.4 % | 33 % | 47.7 % |
| Median OVERTAKE episode | 1.0 s | 2.1 s | 1.0 s |
| Mean s gained per episode | +1.44 m | +1.04 m | −0.05 m |
| Mean speed in episodes, ego / opponent | 2.99 / 2.15 m/s | 3.09 / 2.52 m/s | 3.06 / 3.03 m/s |
| Episode exits (TRAILING / RECOVERY) | 12 / 3 | 27 / 2 | 50 / 0 |
| Collisions | 0 | 0 | 0 |

The networked-bridge runs at 0.5 agree (`ur-pitwall info` on the car-side recordings):
- Run 1: first within 3 m at 44.0 s, passes at 100.7 s, 173.4 s and 243.8 s, avoidance spline in 18.9 % of stack frames.
- Run 2: 42.3 s, passes at 107.8 s and 174.1 s, 19.4 %.

**Does the ego pass?** Yes at 0.5 and 0.6, by Frenet s ordering.
- At 0.5, about 56–64 s after closing to within 3 m.
- At 0.6, about 108 s.
- Every successful pass is an OVERTAKE episode that ends in RECOVERY.

**Are avoidance paths generated?** Yes, in every scenario, for 14–48 % of the time.

**Why 0.7 never completes a pass.**
- An avoidance spline exists almost half the time, but on it the ego is no faster than the opponent: 3.06 vs 3.03 m/s, a mean gain of −0.05 m per episode.
- All 50 episodes abort to TRAILING after a median of 1 s.
- This matches §4.3 of the race report: `check_free` is blocked by the predicted opponent, and there is no closing speed for `overtake_min_closing`.
- At 0.5 and 0.6 the speed advantage on the spline (0.8 and 0.6 m/s) is enough to finish within one OT sector.
- Nothing in the stack's behaviour was changed. The oracle deadlock and the map_test fix still await the user.

## Screenshots (`results/pitwall/`)

| File | Shows |
|---|---|
| `live_1080p_overtake.png` | Live at 0.5, 1080p, final design: OVERTAKE with the avoidance spline, gap and pass markers, link chip, NVIDIA adapter |
| `live_1080p_pass.png` | Live, the moment the gap flips to AHEAD (PASSES 1, P1) |
| `live_1366x768.png` | A second viewer on the same car at 1366×768 (two columns, scrollable plots) |
| `live_pose_confirm.png`, `live_pose_accepted.png` | Initial-pose tool: confirm card with the arrow, then ACCEPTED with the jump |
| `replay_1080p_multidriver.png` | 4 bench drivers on `static_obs3`: driver chips, overlaid trails, state strips |
| `replay_1366x768_multidriver.png` | The same at laptop size |
| `replay_1080p_h2h.png` | Head-to-head bench replay |
| `before/` | The first-version screenshots (red title, default font, neon blocks), for comparison |

## Limitations and future work

- **MCAP (future work):** reading ROS 2 MCAP bags with the pure-Rust `mcap` crate (MIT) would let the viewer open bags recorded on the car without the bridge. It needs CDR decoding of the ur_msgs types, so it is not done here.
- The opponent's Frenet coordinates come from the bridge (projection on `/global_waypoints`), not from the stack.
- Timestamps use the car's ROS clock. With `use_sim_time` that is sim time, and the frame-age display would be off by the sim-to-wall offset. Bench replays use sim time and show no age.
- A viewer that connects mid-session shows laps, Δ best and passes from its connection on; the car-side recording (`record`) has the full history.
- There is no light theme yet.
- The token is a shared secret in clear; see Commands and safety.

#!/usr/bin/env python3
"""Mock UNICORN car for testing the RViz tools on the laptop (car off).

Replaces the hardware + parts of the car stack; the REAL patched ackermann_to_vesc and
vesc_to_odom run next to it (see run_sim.sh). Straight-line longitudinal model only.

  in : /drive (AckermannDriveStamped)               -> built-in cmd_gate -> /vesc/ackermann_cmd
       /vesc/commands/motor/{speed,current,brake,duty_cycle}, /vesc/commands/servo/position
  out: /vesc/sensors/core (50 Hz), /vesc/sensors/servo_position_command,
       /microstrain/imu/data_raw + /microstrain/imu/data (100 Hz, imu_link mounted backwards: x = -body x),
       /livox/imu (200 Hz, acceleration in g like the Mid-360 driver),
       /kiss_loc/twist + /kiss_loc/odometry (10 Hz, localization),
       (the real unicorn_manager runs next to it: run_sim.sh)

TRUE parameters (what the tools should find) are printed at start and in TRUTH below.
"""
import json
import math
import random
import threading
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64, String
from vesc_msgs.msg import VescStateStamped

G = 9.80665
TRUTH = {
    'mass_kg': 3.8,
    'erpm_per_mps': 7350.0,      # true speed_to_erpm_gain (car config says 7200)
    'erpm_offset': 30.0,         # true speed_to_erpm_offset
    'force_per_amp': 0.70,       # N per motor A at the wheel
    'a_traction': 7.0,           # m/s^2, drive traction limit (wheel spin above)
    'p_max_w': 3.8 * 7.0 * 3.5,  # power limit -> v_switch = 3.5 m/s
    'v_noload': 9.0,             # back-EMF: no drive current available above this
    'mu_lock_decel': 6.0,        # brake decel limit (wheel lock above)
    'cr0_n': 1.2,                # rolling resistance [N]
    'cr2_nspm2': 0.05,           # aero drag [N s^2/m^2]
    'current_max': 100.0,
    'reverse_current_max': 40.0,
    'drive_latency_s': 0.025,    # command -> current at the motor
    'imu_bias': 0.12,            # body-x accel bias (floor tilt / mount) [m/s^2]
}
# expected: v_max where P_max/v = drag, v_min from reverse current & back-EMF


class Car:
    def __init__(self):
        self.lock = threading.Lock()
        self.v = 0.0          # body speed [m/s]
        self.x = 0.0
        self.wheel_v = 0.0    # wheel surface speed
        self.a = 0.0          # body acceleration
        self.i_motor = 0.0    # actual motor current [A] (+ forward torque)
        self.mode = 'speed'
        self.value = 0.0
        self.t_cmd = 0.0
        self.queue = []       # (apply_time, mode, value): drive latency

    def command(self, mode, value):
        with self.lock:
            self.queue.append((time.monotonic() + TRUTH['drive_latency_s'], mode, value))
            self.t_cmd = time.monotonic()

    def step(self, dt):
        T = TRUTH
        m = T['mass_kg']
        now = time.monotonic()
        with self.lock:
            while self.queue and self.queue[0][0] <= now:
                _, self.mode, self.value = self.queue.pop(0)
            # command timeout like a VESC (no command for 1 s -> release)
            if now - self.t_cmd > 1.0:
                self.mode, self.value = 'current', 0.0
            v = self.v
            # current the controller asks for
            if self.mode == 'speed':
                v_target = (self.value - T['erpm_offset']) / T['erpm_per_mps']
                i_cmd = 60.0 * (v_target - self.wheel_v)          # VESC speed PID (P only, sim)
                i_cmd = max(-40.0, min(40.0, i_cmd))
            elif self.mode == 'current':
                i_cmd = self.value
            elif self.mode == 'duty':
                i_cmd = 400.0 * (self.value * T['v_noload'] - self.wheel_v)  # (dV - EMF)/R
            elif self.mode == 'brake':
                i_cmd = -math.copysign(abs(self.value), self.wheel_v) if abs(self.wheel_v) > 0.05 else -self.wheel_v * 200
            else:
                i_cmd = 0.0
            # limits: current, back-EMF (no drive torque near no-load speed), power
            i_cmd = max(-T['current_max'], min(T['current_max'], i_cmd))
            if i_cmd < 0 and v <= 0.05 and self.mode in ('current', 'duty'):
                i_cmd = max(-T['reverse_current_max'], i_cmd)
            driving = (i_cmd > 0 and self.wheel_v >= -0.05) or (i_cmd < 0 and self.wheel_v <= 0.05 and self.mode != 'brake')
            if driving:
                av = abs(self.wheel_v)
                emf_room = max(0.0, 1.0 - av / T['v_noload'])
                i_lim = T['current_max'] * emf_room
                if av > 0.05:
                    i_lim = min(i_lim, T['p_max_w'] / (T['force_per_amp'] * av))
                i_cmd = math.copysign(min(abs(i_cmd), i_lim), i_cmd)
            self.i_motor += (i_cmd - self.i_motor) * min(1.0, dt / 0.008)
            f_motor = T['force_per_amp'] * self.i_motor
            # traction
            a_motor = f_motor / m
            lim = T['a_traction'] if driving else T['mu_lock_decel']
            slip = 0.0
            if abs(a_motor) > lim:
                slip = (abs(a_motor) - lim) / lim
                a_motor = math.copysign(lim, a_motor)
            f_res = T['cr0_n'] * math.tanh(v / 0.05) + T['cr2_nspm2'] * v * abs(v)
            a = a_motor - f_res / m
            if abs(v) < 0.02 and abs(a_motor) * m <= T['cr0_n']:
                a = -v / dt  # static friction holds the car
            self.v = v + a * dt
            self.a = a
            self.x += self.v * dt
            if driving and slip > 0:
                self.wheel_v = self.v * (1.0 + 0.5 * slip) + math.copysign(0.2 * slip, self.v or 1.0)
            elif not driving and slip > 0 and abs(self.v) > 0.05:
                self.wheel_v = self.v * max(0.0, 1.0 - slip)      # wheel locks under hard braking
            else:
                self.wheel_v = self.v


class MockCar(Node):
    def __init__(self):
        super().__init__('mock_car')
        self.car = Car()
        self.drive = None
        self.t_drive = 0.0
        self.servo = 0.6392
        self.max_speed, self.max_left, self.max_right, self.timeout = 10.0, 0.31, 0.31, 0.25
        sd = qos_profile_sensor_data
        self.create_subscription(AckermannDriveStamped, '/drive', self.on_drive, 10)
        self.pub_ack = self.create_publisher(AckermannDriveStamped, '/vesc/ackermann_cmd', 10)
        for mode, topic in (('speed', 'speed'), ('current', 'current'), ('brake', 'brake'), ('duty', 'duty_cycle')):
            self.create_subscription(Float64, f'/vesc/commands/motor/{topic}',
                                     lambda m, mode=mode: self.car.command(mode, m.data), 10)
        self.create_subscription(Float64, '/vesc/commands/servo/position', self.on_servo, 10)
        self.pub_core = self.create_publisher(VescStateStamped, '/vesc/sensors/core', 10)
        self.pub_servo = self.create_publisher(Float64, '/vesc/sensors/servo_position_command', 10)
        self.pub_ms_raw = self.create_publisher(Imu, '/microstrain/imu/data_raw', sd)
        self.pub_ms = self.create_publisher(Imu, '/microstrain/imu/data', sd)
        self.pub_lv = self.create_publisher(Imu, '/livox/imu', sd)
        self.pub_tw = self.create_publisher(TwistStamped, '/kiss_loc/twist', 10)
        self.pub_od = self.create_publisher(Odometry, '/kiss_loc/odometry', 10)
        self.pub_mgr = self.create_publisher(
            String, '/unicorn_manager/status',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.02, self.cmd_gate)
        self.create_timer(0.02, self.pub_vesc)
        self.create_timer(0.01, self.pub_microstrain)
        self.create_timer(0.005, self.pub_livox)
        self.create_timer(0.1, self.pub_loc)
        self.loc_v = 0.0
        self.running = True
        threading.Thread(target=self.physics, daemon=True).start()
        self.get_logger().info('mock car ready. TRUTH = ' + json.dumps(TRUTH))

    def physics(self):
        last = time.monotonic()
        while self.running:
            time.sleep(0.001)
            now = time.monotonic()
            self.car.step(now - last)
            last = now

    # --- cmd_gate (same behaviour as the car's) ---
    def on_drive(self, m):
        self.drive = m
        self.t_drive = time.monotonic()

    def cmd_gate(self):
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        if self.drive is not None and time.monotonic() - self.t_drive < self.timeout:
            d = self.drive.drive
            out.drive.speed = max(-self.max_speed, min(self.max_speed, d.speed))
            out.drive.steering_angle = max(-self.max_right, min(self.max_left, d.steering_angle))
        self.pub_ack.publish(out)

    def on_servo(self, m):
        self.servo = m.data
        self.pub_servo.publish(Float64(data=m.data))

    # --- sensors ---
    def pub_vesc(self):
        c = self.car
        msg = VescStateStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state.speed = c.wheel_v * TRUTH['erpm_per_mps'] + TRUTH['erpm_offset'] + random.gauss(0, 15)
        msg.state.current_motor = c.i_motor + random.gauss(0, 0.3)
        msg.state.current_input = max(0.0, c.i_motor * abs(c.wheel_v) / TRUTH['v_noload'])
        msg.state.voltage_input = 16.6 - 0.01 * msg.state.current_input
        msg.state.duty_cycle = c.wheel_v / TRUTH['v_noload']
        self.pub_core.publish(msg)

    def _imu(self, ax_body, scale, sign):
        m = Imu()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'imu'
        m.orientation.w = 1.0
        m.linear_acceleration.x = sign * (ax_body + TRUTH['imu_bias'] + random.gauss(0, 0.25)) / scale
        m.linear_acceleration.y = random.gauss(0, 0.2) / scale
        m.linear_acceleration.z = (G + random.gauss(0, 0.2)) / scale
        m.angular_velocity.z = random.gauss(0, 0.003)
        return m

    def pub_microstrain(self):
        m = self._imu(self.car.a, 1.0, -1.0)   # imu_link is mounted backwards
        self.pub_ms_raw.publish(m)
        self.pub_ms.publish(m)

    def pub_livox(self):
        self.pub_lv.publish(self._imu(self.car.a, G, 1.0))  # Mid-360 driver reports g

    def pub_loc(self):
        c = self.car
        now = self.get_clock().now().to_msg()
        self.loc_v = 0.5 * self.loc_v + 0.5 * (c.v + random.gauss(0, 0.03))
        tw = TwistStamped()
        tw.header.stamp = now
        tw.header.frame_id = 'base_link'
        tw.twist.linear.x = self.loc_v
        self.pub_tw.publish(tw)
        od = Odometry()
        od.header.stamp = now
        od.header.frame_id = 'map'
        od.child_frame_id = 'base_link'
        od.pose.pose.position.x = c.x
        od.pose.pose.orientation.w = 1.0
        od.twist.twist.linear.x = c.wheel_v
        self.pub_od.publish(od)

    def pub_status(self):
        st = {'stamp': time.time(), 'host': 'mock-car (laptop sim)', 'profiles': [], 'topics': [],
              'maps': [], 'maps_dir': '-', 'msg': '시뮬레이터',
              'system': {'battery_v': 16.6, 'cell_v': 4.15, 'cells': 4, 'cell_warn': 3.6, 'cell_crit': 3.4,
                         'current_in': 0.0, 'power_w': 0.0, 'temp_fet': 0.0, 'temp_motor': 0.0, 'vesc_fault': 0}}
        self.pub_mgr.publish(String(data=json.dumps(st)))


def main():
    rclpy.init()
    n = MockCar()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.running = False
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

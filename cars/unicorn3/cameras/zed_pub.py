"""ZED 2 -> ROS 2 without the ZED SDK (NUC car recorder, 2026-12-01).

Reads zedcap's records (zedcap.cpp, zed-open-capture) and publishes
  /zed2/left/image_raw/compressed, /zed2/right/image_raw/compressed   sensor_msgs/CompressedImage (JPEG, unrectified)
  /zed2/left/camera_info, /zed2/right/camera_info                    factory calibration (SN<serial>.conf), plumb_bob
  /zed2/imu (sensor_msgs/Imu, gyro rad/s), /zed2/mag (MagneticField, T), /zed2/pressure (FluidPressure, Pa),
  /zed2/temperature (Temperature)
Stamps: the library clock is mapped to ROS (wall) time with one offset taken at start (detected: steady or wall clock).

    python3 zed_pub.py [--res HD720] [--fps 30] [--jpeg 90] [--conf SN26876361.conf] [--stall-ms 1000]
                       [--restart-wait 0.2] [--cv-threads 1]

When the video stalls, zedcap exits after --stall-ms and is started again after --restart-wait (was 3 s + 2 s).
"""
import argparse
import configparser
import math
import struct
import subprocess
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, FluidPressure, Imu, MagneticField, Temperature

RES_KEY = {"HD720": "HD", "HD1080": "FHD", "HD2K": "2K", "VGA": "VGA"}


def read_exact(f, n):
    """n bytes from the pipe (a raw pipe read may return fewer)."""
    buf = bytearray()
    while len(buf) < n:
        b = f.read(n - len(buf))
        if not b:
            raise EOFError
        buf += b
    return bytes(buf)


def cam_info(conf, side, key, w, h, frame):
    c = conf[f"{side}_CAM_{key}"]
    fx, fy, cx, cy = (float(c[k]) for k in ("fx", "fy", "cx", "cy"))
    m = CameraInfo()
    m.header.frame_id = frame
    m.width, m.height = w, h
    m.distortion_model = "plumb_bob"
    m.d = [float(c["k1"]), float(c["k2"]), float(c["p1"]), float(c["p2"]), float(c["k3"])]
    m.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    m.r = [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]
    m.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--res", default="HD720")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--jpeg", type=int, default=90)
    ap.add_argument("--conf", default="/cams/SN26876361.conf")
    ap.add_argument("--zedcap", default="/opt/zedcap/zedcap")
    ap.add_argument("--stall-ms", type=int, default=1000, help="zedcap exits after this long without a new frame")
    ap.add_argument("--restart-wait", type=float, default=0.2, help="seconds before zedcap is started again")
    ap.add_argument("--cv-threads", type=int, default=1, help="OpenCV threads (many threads are slower here)")
    a, _ = ap.parse_known_args()
    cv2.setNumThreads(a.cv_threads)
    rclpy.init()
    n = rclpy.create_node("zed2_pub")
    log = n.get_logger()
    qi = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    pl = n.create_publisher(CompressedImage, "/zed2/left/image_raw/compressed", qi)
    pr = n.create_publisher(CompressedImage, "/zed2/right/image_raw/compressed", qi)
    pil = n.create_publisher(CameraInfo, "/zed2/left/camera_info", qi)
    pir = n.create_publisher(CameraInfo, "/zed2/right/camera_info", qi)
    pimu = n.create_publisher(Imu, "/zed2/imu", QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
    pmag = n.create_publisher(MagneticField, "/zed2/mag", qi)
    ppr = n.create_publisher(FluidPressure, "/zed2/pressure", qi)
    ptmp = n.create_publisher(Temperature, "/zed2/temperature", qi)
    conf = configparser.ConfigParser()
    conf.read(a.conf)
    key = RES_KEY.get(a.res, "HD")
    off = {"v": None}
    stats = {"V": 0, "I": 0, "M": 0, "E": 0, "t0": time.time()}

    def stamp(ts_ns, msg):
        if off["v"] is None:
            now_w, now_m = time.time(), time.monotonic()
            t = ts_ns * 1e-9
            off["v"] = (now_w - now_m) if abs(t - now_m) < abs(t - now_w) else 0.0   # steady clock -> wall
            log.info(f"zedcap clock: {'steady' if off['v'] else 'wall'}")
        t = ts_ns * 1e-9 + off["v"]
        msg.header.stamp.sec = int(t)
        msg.header.stamp.nanosec = int((t - int(t)) * 1e9)
        return msg

    infos = {}
    while rclpy.ok():   # zedcap exits when the video stops (USB re-enumeration); start it again
        proc = subprocess.Popen([a.zedcap, a.res, str(a.fps), str(a.stall_ms)], stdout=subprocess.PIPE, bufsize=0)
        f = proc.stdout
        off["v"] = None
        try:
            run(f, a, conf, key, infos, stats, stamp, pl, pr, pil, pir, pimu, pmag, ppr, ptmp, log)
        except (EOFError, RuntimeError) as e:
            log.warn(f"zedcap stream ended ({e!r}); restarting in {a.restart_wait} s")
        except KeyboardInterrupt:
            break
        finally:
            proc.terminate()
            log.info(f"zedcap exited ({proc.wait()})")
        time.sleep(a.restart_wait)


def run(f, a, conf, key, infos, stats, stamp, pl, pr, pil, pir, pimu, pmag, ppr, ptmp, log):
    if True:
        while rclpy.ok():
            k = read_exact(f, 1)
            ts = struct.unpack("<Q", read_exact(f, 8))[0]
            if k == b"V":
                w, h, ln = struct.unpack("<3I", read_exact(f, 12))
                buf = np.frombuffer(read_exact(f, ln), np.uint8).reshape(h, w, 2)
                bgr = cv2.cvtColor(buf, cv2.COLOR_YUV2BGR_YUYV)
                half = w // 2
                if not infos:
                    infos["l"] = cam_info(conf, "LEFT", key, half, h, "zed2_left_optical")
                    infos["r"] = cam_info(conf, "RIGHT", key, half, h, "zed2_right_optical")
                    log.info(f"video {w}x{h}")
                for img, pub, side, fr in ((bgr[:, :half], pl, "l", "zed2_left_optical"),
                                           (bgr[:, half:], pr, "r", "zed2_right_optical")):
                    m = CompressedImage()
                    m.format = "jpeg"
                    m.header.frame_id = fr
                    stamp(ts, m)
                    m.data = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, a.jpeg])[1].tobytes()
                    pub.publish(m)
                    ci = infos[side]
                    ci.header.stamp = m.header.stamp
                    (pil if side == "l" else pir).publish(ci)
            elif k == b"I":
                ax, ay, az, gx, gy, gz, tc = struct.unpack("<7f", read_exact(f, 28))
                m = stamp(ts, Imu())
                m.header.frame_id = "zed2_imu"
                m.orientation_covariance[0] = -1.0
                m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = float(ax), float(ay), float(az)
                d = math.pi / 180
                m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gx * d, gy * d, gz * d
                pimu.publish(m)
                if stats["I"] % 100 == 0:
                    t_ = stamp(ts, Temperature())
                    t_.header.frame_id = "zed2_imu"
                    t_.temperature = float(tc)
                    ptmp.publish(t_)
            elif k == b"M":
                mx, my, mz = struct.unpack("<3f", read_exact(f, 12))
                m = stamp(ts, MagneticField())
                m.header.frame_id = "zed2_imu"
                m.magnetic_field.x, m.magnetic_field.y, m.magnetic_field.z = mx * 1e-6, my * 1e-6, mz * 1e-6
                pmag.publish(m)
            elif k == b"E":
                tc, press, hum = struct.unpack("<3f", read_exact(f, 12))
                m = stamp(ts, FluidPressure())
                m.header.frame_id = "zed2_imu"
                m.fluid_pressure = float(press) * 100.0
                ppr.publish(m)
            else:
                raise RuntimeError(f"bad record {k!r}")
            stats[k.decode()] += 1
            if time.time() - stats["t0"] > 10:
                dt = time.time() - stats["t0"]
                log.info("rates Hz: video %.1f imu %.1f mag %.1f env %.1f" %
                         (stats["V"] / dt, stats["I"] / dt, stats["M"] / dt, stats["E"] / dt))
                stats.update(V=0, I=0, M=0, E=0, t0=time.time())


if __name__ == "__main__":
    main()

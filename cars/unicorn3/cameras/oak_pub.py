"""OAK-D Pro -> ROS 2 for the NUC car recorder (2026-12-01). depthai 2.x, everything computed
on the camera; the host only forwards.

  /oak/rgb/image_raw/compressed   CompressedImage, MJPEG encoded on the camera (1080p, quality --jpeg)
  /oak/rgb/camera_info            factory intrinsics at 1920x1080 (rational_polynomial, first 8 of depthai's 14 coeffs)
  /oak/left/image_rect, /oak/right/image_rect   mono8, rectified (--mono 400|800)
  /oak/left/camera_info, /oak/right/camera_info rectified pinhole (right intrinsics, depthai's rectification), P with
                                  baseline
  /oak/depth/image_raw            16UC1 [mm], on-camera stereo, aligned to the rectified left image
  /oak/imu                        sensor_msgs/Imu (BMI270 raw accel + gyro, --imu-hz)
The factory calibration is also written as JSON (--calib-out). Stamps: depthai host-synchronised steady clock -> wall.

    python3 oak_pub.py [--mono 400] [--fps 30] [--jpeg 90] [--ir 0.5] [--imu-hz 200] [--conf 200]
"""
import argparse
import time

import depthai as dai
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mono", type=int, default=400)
    ap.add_argument("--fps", type=float, default=30)
    ap.add_argument("--jpeg", type=int, default=90)
    ap.add_argument("--ir", type=float, default=0.5, help="IR dot projector intensity 0..1 (0 = off; dots help depth, "
                                                         "hurt feature tracking)")
    ap.add_argument("--flood", type=float, default=0.0, help="IR flood LED intensity 0..1")
    ap.add_argument("--imu-hz", type=int, default=200)
    ap.add_argument("--conf", type=int, default=200, help="stereo confidence threshold (0..255, lower = stricter)")
    ap.add_argument("--calib-out", default="/cams/oak_calibration.json")
    a, _ = ap.parse_known_args()
    rclpy.init()
    n = rclpy.create_node("oak_pub")
    log = n.get_logger()
    q = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    p_rgb = n.create_publisher(CompressedImage, "/oak/rgb/image_raw/compressed", q)
    p_rgbi = n.create_publisher(CameraInfo, "/oak/rgb/camera_info", q)
    p_l = n.create_publisher(Image, "/oak/left/image_rect", q)
    p_r = n.create_publisher(Image, "/oak/right/image_rect", q)
    p_li = n.create_publisher(CameraInfo, "/oak/left/camera_info", q)
    p_ri = n.create_publisher(CameraInfo, "/oak/right/camera_info", q)
    p_d = n.create_publisher(Image, "/oak/depth/image_raw", q)
    p_imu = n.create_publisher(Imu, "/oak/imu", QoSProfile(depth=400, reliability=ReliabilityPolicy.RELIABLE))

    mono_wh = (1280, 800) if a.mono >= 800 else (640, 400)
    p = dai.Pipeline()
    cam = p.create(dai.node.ColorCamera)
    cam.setBoardSocket(dai.CameraBoardSocket.CAM_A)
    cam.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
    cam.setFps(a.fps)
    ve = p.create(dai.node.VideoEncoder)
    ve.setDefaultProfilePreset(a.fps, dai.VideoEncoderProperties.Profile.MJPEG)
    ve.setQuality(a.jpeg)
    cam.video.link(ve.input)
    ml, mr = p.create(dai.node.MonoCamera), p.create(dai.node.MonoCamera)
    ml.setBoardSocket(dai.CameraBoardSocket.CAM_B)
    mr.setBoardSocket(dai.CameraBoardSocket.CAM_C)
    for m in (ml, mr):
        m.setResolution(dai.MonoCameraProperties.SensorResolution.THE_800_P if a.mono >= 800
                        else dai.MonoCameraProperties.SensorResolution.THE_400_P)
        m.setFps(a.fps)
    st = p.create(dai.node.StereoDepth)
    st.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.DEFAULT)
    st.setLeftRightCheck(True)
    st.setSubpixel(True)
    st.initialConfig.setConfidenceThreshold(a.conf)
    st.setDepthAlign(dai.StereoDepthProperties.DepthAlign.RECTIFIED_LEFT)
    ml.out.link(st.left)
    mr.out.link(st.right)
    imu = p.create(dai.node.IMU)
    imu.enableIMUSensor([dai.IMUSensor.ACCELEROMETER_RAW, dai.IMUSensor.GYROSCOPE_RAW], a.imu_hz)
    imu.setBatchReportThreshold(5)
    imu.setMaxBatchReports(20)
    outs = {"rgb": ve.bitstream, "rl": st.rectifiedLeft, "rr": st.rectifiedRight, "depth": st.depth, "imu": imu.out}
    for name, o in outs.items():
        x = p.create(dai.node.XLinkOut)
        x.setStreamName(name)
        o.link(x.input)

    off = time.time() - time.monotonic()      # depthai stamps: host steady clock (CLOCK_MONOTONIC)

    def st_(msg, td, frame):
        t = td.total_seconds() + off
        msg.header.stamp.sec = int(t)
        msg.header.stamp.nanosec = int((t - int(t)) * 1e9)
        msg.header.frame_id = frame
        return msg

    while rclpy.ok():
        try:
            with dai.Device(p) as dev:
                if a.ir > 0:
                    dev.setIrLaserDotProjectorIntensity(a.ir)
                if a.flood > 0:
                    dev.setIrFloodLightIntensity(a.flood)
                calib = dev.readCalibration()
                try:
                    calib.eepromToJsonFile(a.calib_out)
                except Exception as e:  # noqa: BLE001
                    log.warn(f"calibration json not written: {e}")
                W, H = mono_wh
                Kr = np.array(calib.getCameraIntrinsics(dai.CameraBoardSocket.CAM_C, W, H))
                B = calib.getBaselineDistance(dai.CameraBoardSocket.CAM_C, dai.CameraBoardSocket.CAM_B) / 100.0
                Kc = np.array(calib.getCameraIntrinsics(dai.CameraBoardSocket.CAM_A, 1920, 1080))
                Dc = list(calib.getDistortionCoefficients(dai.CameraBoardSocket.CAM_A))[:8]

                def ci(frame, K, w, h, tx=0.0, d=None, model="plumb_bob"):
                    m = CameraInfo()
                    m.header.frame_id = frame
                    m.width, m.height = w, h
                    m.distortion_model = model
                    m.d = [float(v) for v in (d or [0.0] * 5)]
                    m.k = [float(v) for v in K.flatten()]
                    m.r = [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]
                    m.p = [K[0, 0], 0.0, K[0, 2], tx, 0.0, K[1, 1], K[1, 2], 0.0, 0.0, 0.0, 1.0, 0.0]
                    m.p = [float(v) for v in m.p]
                    return m
                ci_l = ci("oak_left_optical", Kr, W, H)
                ci_r = ci("oak_right_optical", Kr, W, H, tx=-Kr[0, 0] * B)
                ci_c = ci("oak_rgb_optical", Kc, 1920, 1080, d=Dc, model="rational_polynomial")
                log.info(f"OAK {dev.getDeviceName()} usb {dev.getUsbSpeed().name} imu {dev.getConnectedIMU()} "
                         f"mono {W}x{H} baseline {B:.4f} m")
                qs = {k: dev.getOutputQueue(k, 8, False) for k in outs}
                cnt = {k: 0 for k in outs}
                t0 = time.time()
                while rclpy.ok():
                    busy = False
                    m = qs["rgb"].tryGet()
                    if m is not None:
                        busy = True
                        msg = st_(CompressedImage(), m.getTimestamp(), "oak_rgb_optical")
                        msg.format = "jpeg"
                        msg.data = m.getData().tobytes()
                        p_rgb.publish(msg)
                        ci_c.header.stamp = msg.header.stamp
                        p_rgbi.publish(ci_c)
                        cnt["rgb"] += 1
                    for k, pub, info, frame in (("rl", p_l, ci_l, "oak_left_optical"), ("rr", p_r, ci_r, "oak_right_optical")):
                        m = qs[k].tryGet()
                        if m is not None:
                            busy = True
                            f = m.getCvFrame()
                            msg = st_(Image(), m.getTimestamp(), frame)
                            msg.height, msg.width = f.shape
                            msg.encoding, msg.step = "mono8", f.shape[1]
                            msg.data = f.tobytes()
                            pub.publish(msg)
                            info.header.stamp = msg.header.stamp
                            (p_li if k == "rl" else p_ri).publish(info)
                            cnt[k] += 1
                    m = qs["depth"].tryGet()
                    if m is not None:
                        busy = True
                        f = m.getFrame()
                        msg = st_(Image(), m.getTimestamp(), "oak_left_optical")
                        msg.height, msg.width = f.shape
                        msg.encoding, msg.step = "16UC1", f.shape[1] * 2
                        msg.data = f.astype(np.uint16).tobytes()
                        p_d.publish(msg)
                        cnt["depth"] += 1
                    m = qs["imu"].tryGet()
                    if m is not None:
                        busy = True
                        for pk in m.packets:
                            ac, gy = pk.acceleroMeter, pk.gyroscope
                            msg = st_(Imu(), ac.getTimestamp(), "oak_imu")
                            msg.orientation_covariance[0] = -1.0
                            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = ac.x, ac.y, ac.z
                            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gy.x, gy.y, gy.z
                            p_imu.publish(msg)
                            cnt["imu"] += 1
                    if time.time() - t0 > 10:
                        dt = time.time() - t0
                        log.info("rates Hz: " + " ".join(f"{k} {v / dt:.1f}" for k, v in cnt.items()))
                        cnt = {k: 0 for k in outs}
                        t0 = time.time()
                    if not busy:
                        time.sleep(0.002)
        except KeyboardInterrupt:
            break
        except Exception as e:  # noqa: BLE001
            log.error(f"OAK: {e}; retrying in 3 s")
            time.sleep(3)


if __name__ == "__main__":
    main()

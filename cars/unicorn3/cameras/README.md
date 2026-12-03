# unicorn3 cameras

Camera publishers and recorder for the car's NUC: **ZED 2** and **OAK-D Pro** on USB, published into the car's ROS 2
graph (domain 1, loopback CycloneDDS) from their own container `ur-cams`. The car stack (`ur-pit-car`) and the car
image are not changed. Not part of `ur-pit.yaml` yet: started by hand with `cams.sh`.

| File | |
|---|---|
| `cams.sh` | `build`, `start`, `status`, `rec [name]`, `stoprec`, `stop` (see the header) |
| `Dockerfile` | `ur-cams:jazzy` on top of `unicorn-car:jazzy`: depthai 2.34, OpenCV, zed-open-capture built into `zedcap` |
| `run_pubs.sh` | inside the container: both publishers, each restarted if it exits |
| `zedcap.cpp` | ZED 2 without the ZED SDK or a GPU (Stereolabs zed-open-capture, MIT): frames + IMU/mag/env to stdout |
| `zed_pub.py` | `zedcap` records -> ROS 2 (host JPEG encoding) |
| `oak_pub.py` | OAK-D Pro -> ROS 2 (MJPEG, rectification and stereo done on the camera) |
| `SN26876361.conf` | ZED 2 factory calibration (device calibration of this unit) |
| `bag_check.py` | rates, gaps and a sample image sheet of a recording |

## Topics

| Topic | Type | Rate (2026-12-01 recording) |
|---|---|---|
| `/zed2/{left,right}/image_raw/compressed` | `CompressedImage` JPEG 1280x720, unrectified | 25-27 Hz (target 30) |
| `/zed2/{left,right}/camera_info` | `CameraInfo` plumb_bob, factory | with the images |
| `/zed2/imu`, `/zed2/mag`, `/zed2/pressure`, `/zed2/temperature` | `Imu`, `MagneticField`, `FluidPressure`, `Temperature` | ~380, ~46, ~22, ~4 Hz |
| `/oak/rgb/image_raw/compressed` | `CompressedImage` MJPEG 1920x1080 (on-camera) | 30 Hz |
| `/oak/{left,right}/image_rect` | `Image` mono8 640x400, rectified | 30 Hz |
| `/oak/depth/image_raw` | `Image` 16UC1 mm, aligned to rectified left | 30 Hz |
| `/oak/{rgb,left,right}/camera_info` | `CameraInfo` | with the images |
| `/oak/imu` | `Imu` (BMI270 raw) | ~198 Hz |

Stamps: ZED = library clock mapped to wall time with one offset at start; OAK = depthai host-synchronised steady clock
mapped to wall time. Frame ids are `zed2_{left,right}_optical`, `oak_{rgb,left,right}_optical`, `zed2_imu`,
`oak_imu`; there is **no camera TF and no camera-to-lidar extrinsic yet**. Names, frames and stamps will follow the
camera section of `docs/NODES.md` once it is agreed.

## Use

```bash
cars/unicorn3/cameras/cams.sh build     # once
cars/unicorn3/cameras/cams.sh start
cars/unicorn3/cameras/cams.sh status
cars/unicorn3/cameras/cams.sh rec run1  # every topic -> ~/cam_bags/<date-time>_run1/ (+ .meta/ with calibrations)
cars/unicorn3/cameras/cams.sh stoprec
```

Needs `ros/build.sh` run once in the same checkout (car message packages in `ros/.msgs`), so the recorder can read
every car topic. Options: `OAK_ARGS="--mono 800 --ir 0"`, `ZED_ARGS="--res HD1080 --fps 30"`, `BAGS=<dir>`.

## Known limits

- Recording everything is about **36 MB/s** (~130 GB per hour); ~31 MB/s of it is the uncompressed OAK rectified
  pair and depth. Check the car's free disk before recording.
- ZED: the publisher runs at ~30 Hz, but on 2026-12-01 the video stream stalled for over 3 s a few times while
  driving (no USB disconnect in the kernel log; cause unknown), and each restart of `zedcap` lost 7-8 s of frames
  (3 s stall detection + 2 s wait + ~2.3 s reopen). That, not the Python JPEG encoding (~5 ms per pair), is why the
  recordings average 25-27 Hz. Detection and wait are now 1 s and 0.2 s (`--stall-ms`, `--restart-wait`;
  **unmeasured**).
- zed-open-capture is pinned (`ZED_OPEN_CAPTURE_REF` in the `Dockerfile`) to the commit of the image used on the car
  on 2026-12-01 (read from `/opt/zedcap/zed-open-capture.commit` in that image).
- `oak_pub.py` writes the OAK factory calibration to `oak_calibration.json` in this folder at start (ignored by git).

// zedcap: ZED 2 without the ZED SDK (no GPU needed), for the NUC car recorder (2026-12-01).
// Uses Stereolabs' open-source zed-open-capture (MIT): side-by-side YUYV frames + IMU / magnetometer / environment.
// Writes binary records to stdout for zed_pub.py:
//   'V' u64 ts_ns, u32 w, u32 h, u32 len, bytes (YUYV, left|right side by side)
//   'I' u64 ts_ns, 7 x f32 (ax ay az [m/s^2], gx gy gz [deg/s], temp [C])
//   'M' u64 ts_ns, 3 x f32 (mx my mz [uT])
//   'E' u64 ts_ns, 3 x f32 (temp [C], pressure [hPa], humidity [%])
// Timestamps: the library's clock (video and sensors synchronised with enableSensorSync).
// Usage: zedcap [res: HD720|HD1080|HD2K|VGA] [fps] [stall_ms]
// Exits when no new frame arrives for stall_ms (default 1000); zed_pub.py then starts it again.
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>

#include "sensorcapture.hpp"
#include "videocapture.hpp"

static std::mutex g_out;
static std::atomic<bool> g_run{true};

static void put(char kind, uint64_t ts, const void *payload, size_t n) {
  std::lock_guard<std::mutex> lk(g_out);
  if (fwrite(&kind, 1, 1, stdout) != 1 || fwrite(&ts, 8, 1, stdout) != 1 || fwrite(payload, 1, n, stdout) != n) {
    g_run = false;
  }
}

int main(int argc, char **argv) {
  std::string res = argc > 1 ? argv[1] : "HD720";
  int fps = argc > 2 ? atoi(argv[2]) : 30;
  int stall_ms = argc > 3 ? atoi(argv[3]) : 1000;
  if (stall_ms < 200) stall_ms = 200;
  sl_oc::video::VideoParams p;
  p.res = res == "HD2K"     ? sl_oc::video::RESOLUTION::HD2K
          : res == "HD1080" ? sl_oc::video::RESOLUTION::HD1080
          : res == "VGA"    ? sl_oc::video::RESOLUTION::VGA
                            : sl_oc::video::RESOLUTION::HD720;
  p.fps = fps >= 100 ? sl_oc::video::FPS::FPS_100
          : fps >= 60 ? sl_oc::video::FPS::FPS_60
          : fps >= 30 ? sl_oc::video::FPS::FPS_30
                      : sl_oc::video::FPS::FPS_15;
  p.verbose = sl_oc::VERBOSITY::ERROR;
  sl_oc::video::VideoCapture cap(p);
  if (!cap.initializeVideo(-1)) {
    fprintf(stderr, "[zedcap] cannot open the ZED video\n");
    return 1;
  }
  int sn = cap.getSerialNumber();
  int w = 0, h = 0;
  cap.getFrameSize(w, h);
  fprintf(stderr, "[zedcap] serial %d, %dx%d @ %d\n", sn, w, h, fps);
  sl_oc::sensors::SensorCapture sens(sl_oc::VERBOSITY::ERROR);
  bool have_sens = sens.initializeSensors(sn);
  if (have_sens) {
    cap.enableSensorSync(&sens);
  } else {
    fprintf(stderr, "[zedcap] sensors not opened (video only)\n");
  }
  setvbuf(stdout, nullptr, _IOFBF, 1 << 22);
  std::thread st([&] {
    while (g_run && have_sens) {
      const auto imu = sens.getLastIMUData(5000);
      if (imu.valid == sl_oc::sensors::data::Imu::NEW_VAL) {
        float v[7] = {imu.aX, imu.aY, imu.aZ, imu.gX, imu.gY, imu.gZ, imu.temp};
        put('I', imu.timestamp, v, sizeof v);
      }
      const auto mag = sens.getLastMagnetometerData(1);
      if (mag.valid == sl_oc::sensors::data::Magnetometer::NEW_VAL) {
        float v[3] = {mag.mX, mag.mY, mag.mZ};
        put('M', mag.timestamp, v, sizeof v);
      }
      const auto env = sens.getLastEnvironmentData(1);
      if (env.valid == sl_oc::sensors::data::Environment::NEW_VAL) {
        float v[3] = {env.temp, env.press, env.humid};
        put('E', env.timestamp, v, sizeof v);
      }
    }
  });
  uint64_t last = 0;
  int idle = 0;
  while (g_run) {
    const sl_oc::video::Frame f = cap.getLastFrame(200);
    if (f.data == nullptr || f.timestamp == last) {
      // no new frame for stall_ms (the stream stalls now and then on the car, 2026-12-01): exit, zed_pub.py starts
      // us again. A fresh process is used instead of reopening in place: SensorCapture keeps a raw pointer to the
      // VideoCapture it is synchronised with.
      if (++idle * 200 >= stall_ms) {
        fprintf(stderr, "[zedcap] no video for %d ms, exiting\n", stall_ms);
        g_run = false;
      }
      continue;
    }
    idle = 0;
    last = f.timestamp;
    uint32_t hdr[3] = {(uint32_t)f.width, (uint32_t)f.height, (uint32_t)(f.width * f.height * f.channels)};
    std::lock_guard<std::mutex> lk(g_out);
    char k = 'V';
    if (fwrite(&k, 1, 1, stdout) != 1 || fwrite(&f.timestamp, 8, 1, stdout) != 1 || fwrite(hdr, 4, 3, stdout) != 3 ||
        fwrite(f.data, 1, hdr[2], stdout) != hdr[2] || fflush(stdout) != 0) {
      g_run = false;
    }
  }
  g_run = false;
  st.join();
  return 0;
}

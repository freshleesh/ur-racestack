// Drives the ORIGINAL detect.cpp, grid_filter.cpp and frenet_conversion.cc against stub ROS and
// OpenCV headers (baseline/cpp_harness/stubs). See baseline/gen_perception_fixtures.py.
//
//   detect_harness <case file> <out json> [bench_repeats]
//
// Case file, text, with doubles in any strtod format:
//   share <dir>            directory holding maps/<map>/<map>.{yaml,png}
//   p <name> <number>      numeric parameter
//   b <name> <0|1>         bool parameter
//   s <name> <string>      string parameter
//   w <id> <s> <x> <y> <psi> <d_left> <d_right>    one waypoint
//   frenet <x> <y> <full> <seed>     query GetFrenetPoint
//   globalpt <s> <d>                 query GetGlobalPoint
//   odom <x> <y> <th> <vx> <vy> <seed>  query GetFrenetOdometry
//   closest_s <s>                    query GetClosestIndex(s)
//   erode_dump <path>                write erodedImage after loading
//   scan_bin <path>                  raw little-endian float32 file
//   t <offset beams> <n> <angle_min> <angle_inc> <tx> <ty> <tz> <qx> <qy> <qz> <qw>  one tick
//   tnone <offset beams> <n> <angle_min> <angle_inc>   one tick where the tf lookup fails
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <cstring>

#include "ros_stub.hpp"
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <limits>
#include <math.h>
#include <mutex>
#include <vector>
#include <string>
#include <functional>

#define private public
#include "detect.h"
#undef private
#define main detect_main
#include "../../../unicorn-racing-stack/perception/src/detect.cpp"
#undef main
#include "../../../unicorn-racing-stack/race_utils/f110_utils/libs/grid_filter/src/grid_filter.cpp"
#include "../../../unicorn-racing-stack/race_utils/f110_utils/libs/frenet_conversion/src/frenet_conversion.cc"

struct Tick {
  size_t offset, n;
  float angle_min, angle_inc;
  bool has_tf;
  double tf[7];
};

static void num(FILE *o, double v) {
  if (std::isfinite(v)) std::fprintf(o, "%.17g", v);
  else std::fprintf(o, "null");
}

static void apply_tf(Detect &det, const Tick &t) {
  det.tf_buffer_->available = t.has_tf;
  if (t.has_tf) {
    auto &tr = det.tf_buffer_->current.transform;
    tr.translation.x = t.tf[0]; tr.translation.y = t.tf[1]; tr.translation.z = t.tf[2];
    tr.rotation.x = t.tf[3]; tr.rotation.y = t.tf[4]; tr.rotation.z = t.tf[5]; tr.rotation.w = t.tf[6];
  }
}

int main(int argc, char **argv) {
  if (argc < 3) return 2;
  std::ifstream in(argv[1]);
  FILE *o = std::fopen(argv[2], "w");
  int repeats = argc > 3 ? std::atoi(argv[3]) : 0;
  std::vector<f110_msgs::msg::Wpnt> wpnts;
  std::vector<float> scans;
  std::vector<Tick> ticks;
  std::vector<std::string> queries;
  std::string dump, line;
  while (std::getline(in, line)) {
    std::stringstream ss(line);
    std::string k; ss >> k;
    if (k == "share") ss >> stub::share_dir;
    else if (k == "p") { std::string n, v; ss >> n >> v; rclcpp::Parameter p; p.name = n; p.d = std::strtod(v.c_str(), nullptr); stub::overrides[n] = p; }
    else if (k == "b") { std::string n; int v; ss >> n >> v; rclcpp::Parameter p; p.name = n; p.b = v; p.type = rclcpp::ParameterType::PARAMETER_BOOL; stub::overrides[n] = p; }
    else if (k == "s") { std::string n, v; ss >> n >> v; rclcpp::Parameter p; p.name = n; p.s = v; p.type = rclcpp::ParameterType::PARAMETER_STRING; stub::overrides[n] = p; }
    else if (k == "w") {
      f110_msgs::msg::Wpnt w; std::string a[7];
      for (auto &x : a) ss >> x;
      w.id = std::atoi(a[0].c_str()); w.s_m = std::strtod(a[1].c_str(), nullptr); w.x_m = std::strtod(a[2].c_str(), nullptr);
      w.y_m = std::strtod(a[3].c_str(), nullptr); w.psi_rad = std::strtod(a[4].c_str(), nullptr);
      w.d_left = std::strtod(a[5].c_str(), nullptr); w.d_right = std::strtod(a[6].c_str(), nullptr);
      wpnts.push_back(w);
    }
    else if (k == "frenet" || k == "globalpt" || k == "odom" || k == "closest_s") queries.push_back(line);
    else if (k == "erode_dump") ss >> dump;
    else if (k == "scan_bin") {
      std::string p; ss >> p;
      std::ifstream b(p, std::ios::binary | std::ios::ate);
      size_t bytes = b.tellg(); b.seekg(0);
      scans.resize(bytes / 4);
      b.read(reinterpret_cast<char *>(scans.data()), bytes);
    }
    else if (k == "t" || k == "tnone") {
      Tick t{}; std::string a, m, inc;
      ss >> t.offset >> t.n >> m >> inc;
      t.angle_min = static_cast<float>(std::strtod(m.c_str(), nullptr));
      t.angle_inc = static_cast<float>(std::strtod(inc.c_str(), nullptr));
      t.has_tf = k == "t";
      if (t.has_tf) for (double &v : t.tf) { ss >> a; v = std::strtod(a.c_str(), nullptr); }
      ticks.push_back(t);
    }
  }

  auto det_ptr = std::make_shared<Detect>();
  Detect &det = *det_ptr;
  if (!wpnts.empty()) {
    auto path = std::make_shared<f110_msgs::msg::WpntArray>();
    path->wpnts = wpnts;
    det.pathCb(path);
  }
  if (!dump.empty()) {
    FILE *d = std::fopen(dump.c_str(), "wb");
    std::fwrite(det.GridFilter_.erodedImage.data.data(), 1, det.GridFilter_.erodedImage.data.size(), d);
    std::fclose(d);
  }

  std::vector<sensor_msgs::msg::LaserScan::ConstSharedPtr> msgs;
  for (const Tick &t : ticks) {
    auto m = std::make_shared<sensor_msgs::msg::LaserScan>();
    m->angle_min = t.angle_min; m->angle_increment = t.angle_inc;
    m->ranges.assign(scans.begin() + t.offset, scans.begin() + t.offset + t.n);
    msgs.push_back(m);
  }

  if (repeats > 0) {
    // Same stages as the Rust bench: no markers. Time per tick is in nanoseconds.
    using clk = std::chrono::steady_clock;
    std::vector<double> total, cluster, fit;
    for (int r = 0; r < repeats; ++r) {
      for (size_t i = 0; i < msgs.size(); ++i) {
        apply_tf(det, ticks[i]);
        auto t0 = clk::now();
        auto clusters = det.clustering(msgs[i]);
        auto t1 = clk::now();
        auto fits = det.fittingLShape(clusters);
        auto t2 = clk::now();
        det.checkObstacles(fits);
        det.publishObstaclesMessage();
        auto t3 = clk::now();
        total.push_back(std::chrono::duration<double, std::nano>(t3 - t0).count());
        cluster.push_back(std::chrono::duration<double, std::nano>(t1 - t0).count());
        fit.push_back(std::chrono::duration<double, std::nano>(t2 - t1).count());
      }
    }
    auto mean = [](const std::vector<double> &v) { double s = 0; for (double x : v) s += x; return s / v.size(); };
    auto pct = [](std::vector<double> v, double q) { std::sort(v.begin(), v.end()); return v[static_cast<size_t>(q * (v.size() - 1))]; };
    std::fprintf(o, "{\"ticks\":%zu,\"mean_ns\":%.0f,\"p50_ns\":%.0f,\"p99_ns\":%.0f,\"max_ns\":%.0f,\"cluster_mean_ns\":%.0f,\"fit_mean_ns\":%.0f}\n",
                 total.size(), mean(total), pct(total, 0.5), pct(total, 0.99), pct(total, 1.0), mean(cluster), mean(fit));
    std::fclose(o);
    return 0;
  }

  std::fprintf(o, "{\"queries\":[");
  bool first = true;
  int seed_out = 0;
  for (const std::string &q : queries) {
    std::stringstream ss(q);
    std::string k; ss >> k;
    auto rd = [&]() { std::string a; ss >> a; return std::strtod(a.c_str(), nullptr); };
    if (!first) std::fprintf(o, ",");
    first = false;
    std::fprintf(o, "[");
    if (k == "frenet") {
      double x = rd(), y = rd(); int full = static_cast<int>(rd()); int idx = static_cast<int>(rd());
      double s, d;
      det.frenet_converter_.GetFrenetPoint(x, y, &s, &d, &idx, full);
      num(o, s); std::fprintf(o, ","); num(o, d); std::fprintf(o, ",%d", idx);
    } else if (k == "globalpt") {
      double s = rd(), d = rd(), x, y;
      det.frenet_converter_.GetGlobalPoint(s, d, &x, &y);
      num(o, x); std::fprintf(o, ","); num(o, y);
    } else if (k == "odom") {
      double x = rd(), y = rd(), th = rd(), vx = rd(), vy = rd(); int idx = static_cast<int>(rd());
      double s, d, vs, vd;
      det.frenet_converter_.GetFrenetOdometry(x, y, th, vx, vy, &s, &d, &vs, &vd, &idx);
      num(o, s); std::fprintf(o, ","); num(o, d); std::fprintf(o, ","); num(o, vs); std::fprintf(o, ","); num(o, vd); std::fprintf(o, ",%d", idx);
    } else if (k == "closest_s") {
      double s = rd();
      det.frenet_converter_.GetClosestIndex(s, &seed_out);
      std::fprintf(o, "%d", seed_out);
    }
    std::fprintf(o, "]");
  }
  std::fprintf(o, "],\"ticks\":[\n");
  for (size_t i = 0; i < msgs.size(); ++i) {
    apply_tf(det, ticks[i]);
    det.laserCb(msgs[i]);
    // Run the real timer body, then recompute clusters to record them: clustering depends only
    // on the scan, the transform and the parameters.
    det.timerCallback();
    auto clusters = det.clustering(msgs[i]);
    if (i) std::fprintf(o, ",\n");
    std::fprintf(o, "{\"clusters\":[");
    for (size_t c = 0; c < clusters.size(); ++c) {
      double sx = 0, sy = 0;
      for (auto &p : clusters[c]) { sx += p.first; sy += p.second; }
      if (c) std::fprintf(o, ",");
      std::fprintf(o, "[%zu,", clusters[c].size());
      num(o, clusters[c].front().first); std::fprintf(o, ","); num(o, clusters[c].front().second); std::fprintf(o, ",");
      num(o, clusters[c].back().first); std::fprintf(o, ","); num(o, clusters[c].back().second); std::fprintf(o, ",");
      num(o, sx); std::fprintf(o, ","); num(o, sy); std::fprintf(o, "]");
    }
    auto fits = det.fittingLShape(clusters);
    std::fprintf(o, "],\"fits\":[");
    for (size_t c = 0; c < fits.size(); ++c) {
      if (c) std::fprintf(o, ",");
      std::fprintf(o, "[");
      num(o, fits[c].center_x); std::fprintf(o, ","); num(o, fits[c].center_y); std::fprintf(o, ",");
      num(o, fits[c].size); std::fprintf(o, ","); num(o, fits[c].theta); std::fprintf(o, "]");
    }
    std::fprintf(o, "],\"obstacles\":[");
    const auto &obs = det.obstacles_msg_pub_->last.obstacles;
    for (size_t c = 0; c < obs.size(); ++c) {
      if (c) std::fprintf(o, ",");
      std::fprintf(o, "[%d,", obs[c].id);
      num(o, obs[c].s_start); std::fprintf(o, ","); num(o, obs[c].s_end); std::fprintf(o, ",");
      num(o, obs[c].d_right); std::fprintf(o, ","); num(o, obs[c].d_left); std::fprintf(o, ",");
      num(o, obs[c].s_center); std::fprintf(o, ","); num(o, obs[c].d_center); std::fprintf(o, ",");
      num(o, obs[c].size); std::fprintf(o, "]");
    }
    std::fprintf(o, "]}");
  }
  std::fprintf(o, "]}\n");
  std::fclose(o);
  return 0;
}

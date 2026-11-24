// Offline driver for the stack's Cartographer fork (unicorn-racing-stack/state_estimation/cartographer +
// cartographer_ros, built unchanged in the unicorn-slam-baseline:jazzy image), for the real 1111 runs.
//
// It reproduces what cartographer_node does with each message on the car, without ROS transport:
//   options     cartographer_ros::LoadOptions(configuration_directory, configuration_basename)
//               (stack_master/config/{mapping_2d,localization_2d}.lua + the fork's configuration_files)
//   map builder cartographer::mapping::CreateMapBuilder(node_options.map_builder_options)
//   messages    sensor_msgs LaserScan (/scan) and Imu (/vesc/sensors/imu) built from the recorded data,
//               handed to cartographer_ros::SensorBridge (LaserScan -> 10 subdivisions, TF to tracking
//               frame) in recorded arrival order, paced to the recorded timing (--rate 1 = real time)
//   TF          static: base_link->laser (0.27, 0, 0.11), base_link->vesc_imu_rot (0), vesc_imu_rot->
//               vesc_imu (yaw --imu_yaw_deg; the stack's static_transforms.yaml says 90, the recorded VESC
//               IMU axes are the vehicle axes, i.e. 0)
//   start pose  like set_initial_pose_node.py -> /start_trajectory (use_initial_pose, relative to
//               trajectory 0, timestamp 0), except that the relative pose is computed so that the start
//               lands exactly on the requested map pose (the service composes it with the FIRST NODE of
//               trajectory 0, not the map origin; the offset is written to the stats).
//   metrics     a recording metrics::FamilyFactory (the car runs cartographer_node -collect_metrics)
//
// Modes:
//   map: --config_dir D --config_basename mapping_2d.lua --runs a.bin,b.bin,... --inits "x,y,yaw;..." (map pose
//        of each run's start; first ignored) --out PREFIX [--rate R]   -> PREFIX.pbstream, PREFIX.nodes.csv
//   loc: --config_dir D --config_basename localization_2d.lua --pbstream P --data run.bin --init x,y,yaw
//        --out PREFIX [--rate R] [--start_scan K]
// Common: --imu_yaw_deg A, --floor_mask 1 (drop beams with bearing -45..90 deg and range < 5 m),
//   --time_offset S (loc: add S seconds to every message stamp; outputs are on the original clock). Needed
//   because the map runs were recorded up to 2 h AFTER some evaluation runs: Cartographer only searches
//   constraints from a node to a submap of another trajectory while max(node time, the submap's newest
//   node time) < last connection time + global_constraint_search_after_n_seconds (1000 s), so a map from
//   the "future" is partly or wholly ignored. On the car the map is always older than the session.
//   --scan_time_offset S (diagnostic: add S seconds to the scan stamps only, e.g. -0.02818 to undo the
//   Hokuyo's late header stamps; the car does not do this).
// Outputs: PREFIX.poses.csv (one row per local SLAM result), PREFIX.opt.csv (global optimizations),
//          PREFIX.metrics.csv (metric snapshots every 0.5 s of data), PREFIX.stats.json.
#include <sys/resource.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "cartographer/common/time.h"
#include "cartographer/io/proto_stream.h"
#include "cartographer/mapping/map_builder.h"
#include "cartographer/mapping/map_builder_interface.h"
#include "cartographer/metrics/family_factory.h"
#include "cartographer/metrics/register.h"
#include "cartographer/transform/transform.h"
#include "cartographer_ros/node_options.h"
#include "cartographer_ros/sensor_bridge.h"
#include "cartographer_ros/time_conversion.h"
#include "cartographer_ros/trajectory_options.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "glog/logging.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"

namespace carto = ::cartographer;
using carto::mapping::TrajectoryBuilderInterface;
using carto::transform::Rigid2d;
using carto::transform::Rigid3d;
using Clock = std::chrono::steady_clock;

// ---------------------------------------------------------------- metrics
struct Rec {
  std::mutex m;
  double value = 0, sum = 0;
  long count = 0;
  std::vector<double> obs;
};
class RecGauge : public carto::metrics::Gauge {
 public:
  explicit RecGauge(Rec* r) : r_(r) {}
  void Increment() override { Increment(1.0); }
  void Increment(double v) override { std::lock_guard<std::mutex> l(r_->m); r_->value += v; }
  void Decrement() override { Decrement(1.0); }
  void Decrement(double v) override { std::lock_guard<std::mutex> l(r_->m); r_->value -= v; }
  void Set(double v) override { std::lock_guard<std::mutex> l(r_->m); r_->value = v; }
  Rec* r_;
};
class RecCounter : public carto::metrics::Counter {
 public:
  explicit RecCounter(Rec* r) : r_(r) {}
  void Increment() override { Increment(1.0); }
  void Increment(double v) override { std::lock_guard<std::mutex> l(r_->m); r_->value += v; ++r_->count; }
  Rec* r_;
};
class RecHistogram : public carto::metrics::Histogram {
 public:
  explicit RecHistogram(Rec* r) : r_(r) {}
  void Observe(double v) override {
    std::lock_guard<std::mutex> l(r_->m);
    r_->sum += v;
    ++r_->count;
    if (r_->obs.size() < 2000000) r_->obs.push_back(v);
  }
  Rec* r_;
};
template <typename M, typename Impl>
class RecFamily : public carto::metrics::Family<M> {
 public:
  RecFamily(std::string name, std::map<std::string, Rec*>* all, std::mutex* mu) : name_(name), all_(all), mu_(mu) {}
  M* Add(const std::map<std::string, std::string>& labels) override {
    std::string key = name_;
    for (const auto& kv : labels) key += "|" + kv.first + "=" + kv.second;
    std::lock_guard<std::mutex> l(*mu_);
    auto* r = new Rec();
    (*all_)[key] = r;
    auto* m = new Impl(r);
    return m;
  }
  std::string name_;
  std::map<std::string, Rec*>* all_;
  std::mutex* mu_;
};
class RecFactory : public carto::metrics::FamilyFactory {
 public:
  carto::metrics::Family<carto::metrics::Counter>* NewCounterFamily(const std::string& n, const std::string&) override {
    return new RecFamily<carto::metrics::Counter, RecCounter>(n, &all, &mu);
  }
  carto::metrics::Family<carto::metrics::Gauge>* NewGaugeFamily(const std::string& n, const std::string&) override {
    return new RecFamily<carto::metrics::Gauge, RecGauge>(n, &all, &mu);
  }
  carto::metrics::Family<carto::metrics::Histogram>* NewHistogramFamily(
      const std::string& n, const std::string&, const carto::metrics::Histogram::BucketBoundaries&) override {
    return new RecFamily<carto::metrics::Histogram, RecHistogram>(n, &all, &mu);
  }
  std::map<std::string, Rec*> all;
  std::mutex mu;
};

// ---------------------------------------------------------------- data
struct Scan { double th, tb; std::vector<float> r; };
struct Imu { double th, tb, v[10]; };
struct Data {
  uint32_t nb = 0;
  double amin, amax, ainc, tinc, tscan, rmin, rmax;
  std::vector<Scan> scans;
  std::vector<Imu> imu;
};

Data ReadData(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  CHECK(f) << "cannot open " << path;
  char magic[8];
  f.read(magic, 8);
  CHECK(std::string(magic, 8) == "P2CB0001") << path;
  Data d;
  f.read(reinterpret_cast<char*>(&d.nb), 4);
  double h[7];
  f.read(reinterpret_cast<char*>(h), sizeof(h));
  d.amin = h[0]; d.amax = h[1]; d.ainc = h[2]; d.tinc = h[3]; d.tscan = h[4]; d.rmin = h[5]; d.rmax = h[6];
  uint64_t n;
  f.read(reinterpret_cast<char*>(&n), 8);
  d.scans.resize(n);
  for (auto& s : d.scans) {
    f.read(reinterpret_cast<char*>(&s.th), 8);
    f.read(reinterpret_cast<char*>(&s.tb), 8);
    s.r.resize(d.nb);
    f.read(reinterpret_cast<char*>(s.r.data()), 4 * d.nb);
  }
  f.read(reinterpret_cast<char*>(&n), 8);
  d.imu.resize(n);
  for (auto& m : d.imu) {
    double rec[12];
    f.read(reinterpret_cast<char*>(rec), sizeof(rec));
    m.th = rec[0]; m.tb = rec[1];
    std::memcpy(m.v, rec + 2, sizeof(m.v));
  }
  CHECK(f) << "short read " << path;
  return d;
}

rclcpp::Time RosTime(double t) { return rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9)), RCL_ROS_TIME); }

// ---------------------------------------------------------------- args
std::map<std::string, std::string> ParseArgs(int argc, char** argv) {
  std::map<std::string, std::string> a;
  for (int i = 2; i + 1 < argc; i += 2) {
    std::string k = argv[i];
    CHECK(k.rfind("--", 0) == 0) << "bad arg " << k;
    a[k.substr(2)] = argv[i + 1];
  }
  return a;
}
std::vector<double> Nums(const std::string& s, char sep = ',') {
  std::vector<double> v;
  std::stringstream ss(s);
  std::string x;
  while (std::getline(ss, x, sep)) v.push_back(std::stod(x));
  return v;
}
std::vector<std::string> Split(const std::string& s, char sep) {
  std::vector<std::string> v;
  std::stringstream ss(s);
  std::string x;
  while (std::getline(ss, x, sep)) v.push_back(x);
  return v;
}

geometry_msgs::msg::TransformStamped Tf(const std::string& parent, const std::string& child, double x, double y,
                                       double z, double yaw) {
  geometry_msgs::msg::TransformStamped t;
  t.header.frame_id = parent;
  t.child_frame_id = child;
  t.transform.translation.x = x;
  t.transform.translation.y = y;
  t.transform.translation.z = z;
  t.transform.rotation.z = std::sin(yaw / 2);
  t.transform.rotation.w = std::cos(yaw / 2);
  return t;
}

// ---------------------------------------------------------------- runner
struct PoseRow {
  double t, x, y, yaw, lx, ly, lyaw, mx, my, myaw, fg_ms, wall_s;
  int inserted;
};
struct OptRow { double wall_s, fed_t; long last_node; long n; };

double CpuSeconds() {
  rusage u;
  getrusage(RUSAGE_SELF, &u);
  return u.ru_utime.tv_sec + 1e-6 * u.ru_utime.tv_usec + u.ru_stime.tv_sec + 1e-6 * u.ru_stime.tv_usec;
}

std::string Json(double v) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream o;
  o.precision(10);
  o << v;
  return o.str();
}

class Runner {
 public:
  Runner(const std::map<std::string, std::string>& a) : a_(a) {
    const std::string dir = a.at("config_dir"), base = a.at("config_basename");
    std::tie(node_options_, traj_options_) = cartographer_ros::LoadOptions(dir, base);
    node_options_.lookup_transform_timeout_sec = 0.;   // static TF only (as the offline node)
    rate_ = a.count("rate") ? std::stod(a.at("rate")) : 1.0;
    floor_mask_ = a.count("floor_mask") && a.at("floor_mask") == "1";
    imu_yaw_ = (a.count("imu_yaw_deg") ? std::stod(a.at("imu_yaw_deg")) : 0.0) * M_PI / 180.0;
    time_offset_ = a.count("time_offset") ? std::stod(a.at("time_offset")) : 0.0;
    scan_time_offset_ = a.count("scan_time_offset") ? std::stod(a.at("scan_time_offset")) : 0.0;
    out_ = a.at("out");
    carto::metrics::RegisterAllMetrics(&factory_);
    map_builder_ = carto::mapping::CreateMapBuilder(node_options_.map_builder_options);
    clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    tf_ = std::make_unique<tf2_ros::Buffer>(clock_);
    tf_->setUsingDedicatedThread(true);
    tf_->setTransform(Tf("base_link", "laser", 0.27, 0.0, 0.11, 0.0), "static", true);
    tf_->setTransform(Tf("base_link", "vesc_imu_rot", 0.0, 0.0, 0.0, 0.0), "static", true);
    tf_->setTransform(Tf("vesc_imu_rot", "vesc_imu", 0.0, 0.0, 0.0, imu_yaw_), "static", true);
    map_builder_->pose_graph()->SetGlobalSlamOptimizationCallback(
        [this](const std::map<int, carto::mapping::SubmapId>&, const std::map<int, carto::mapping::NodeId>& nodes) {
          std::lock_guard<std::mutex> l(opt_mu_);
          long last = -1;
          auto it = nodes.find(active_traj_);
          if (it != nodes.end()) last = it->second.node_index;
          opt_.push_back({Wall(), fed_t_.load(), last, static_cast<long>(opt_.size()) + 1});
        });
    wall0_ = Clock::now();
  }

  double Wall() const { return std::chrono::duration<double>(Clock::now() - wall0_).count(); }

  // Waits until the pose graph work queue has stayed empty for 0.3 s (after loading a state, the car's
  // node has long finished this before anyone sets the initial pose).
  double WaitIdle(double max_s) {
    const double t0 = Wall();
    int quiet = 0;
    while (Wall() - t0 < max_s && quiet < 15) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      double q = 0;
      {
        std::lock_guard<std::mutex> l(factory_.mu);
        auto it = factory_.all.find("mapping_2d_pose_graph_work_queue_size");
        if (it != factory_.all.end()) {
          std::lock_guard<std::mutex> l2(it->second->m);
          q = it->second->value;
        }
      }
      quiet = q == 0 ? quiet + 1 : 0;
    }
    return Wall() - t0;
  }

  // Pose of trajectory 0's first node (what /start_trajectory's relative pose is applied to).
  Rigid3d FirstNodeOfTrajectory0() {
    const auto nodes = map_builder_->pose_graph()->GetTrajectoryNodePoses();
    auto it = nodes.BeginOfTrajectory(0);
    CHECK(it != nodes.EndOfTrajectory(0)) << "trajectory 0 has no nodes";
    return it->data.global_pose;
  }

  int StartTrajectory(bool with_initial_pose, const std::vector<double>& init) {
    cartographer_ros::TrajectoryOptions opts = traj_options_;
    if (with_initial_pose) {
      const Rigid3d first = FirstNodeOfTrajectory0();
      const Rigid3d desired = carto::transform::Embed3D(Rigid2d({init[0], init[1]}, init[2]));
      const Rigid3d relative = first.inverse() * desired;
      first_node_ = carto::transform::Project2D(first);
      carto::mapping::proto::InitialTrajectoryPose p;
      p.set_to_trajectory_id(0);
      *p.mutable_relative_pose() = carto::transform::ToProto(relative);
      p.set_timestamp(carto::common::ToUniversal(cartographer_ros::FromRos(rclcpp::Time(0))));
      *opts.trajectory_builder_options.mutable_initial_trajectory_pose() = p;
    }
    std::set<TrajectoryBuilderInterface::SensorId> ids;
    using ST = TrajectoryBuilderInterface::SensorId::SensorType;
    CHECK_EQ(opts.num_laser_scans, 1);
    ids.insert({ST::RANGE, "scan"});
    if (opts.trajectory_builder_options.trajectory_builder_2d_options().use_imu_data()) ids.insert({ST::IMU, "imu"});
    use_imu_ = opts.trajectory_builder_options.trajectory_builder_2d_options().use_imu_data();
    CHECK(!opts.use_odometry) << "odometry input not implemented (the stack's lua files have use_odometry = false)";
    const int tid = map_builder_->AddTrajectoryBuilder(
        ids, opts.trajectory_builder_options,
        [this](int traj, carto::common::Time time, Rigid3d local_pose, carto::sensor::RangeData,
               std::unique_ptr<const TrajectoryBuilderInterface::InsertionResult> ins) {
          const double fg = std::chrono::duration<double>(Clock::now() - call_start_).count() * 1e3;
          const Rigid3d l2m = map_builder_->pose_graph()->GetLocalToGlobalTransform(traj);
          const Rigid2d g = carto::transform::Project2D(l2m * local_pose);
          const Rigid2d l = carto::transform::Project2D(local_pose);
          const Rigid2d m = carto::transform::Project2D(l2m);
          rows_.push_back({cartographer_ros::ToRos(time).seconds() - time_offset_, g.translation().x(), g.translation().y(),
                           g.rotation().angle(), l.translation().x(), l.translation().y(), l.rotation().angle(),
                           m.translation().x(), m.translation().y(), m.rotation().angle(), fg, Wall(),
                           ins != nullptr ? 1 : 0});
        });
    active_traj_ = tid;
    bridge_ = std::make_unique<cartographer_ros::SensorBridge>(opts.num_subdivisions_per_laser_scan, opts.tracking_frame,
                                                               node_options_.lookup_transform_timeout_sec, tf_.get(),
                                                               map_builder_->GetTrajectoryBuilder(tid));
    tracking_frame_ = opts.tracking_frame;
    return tid;
  }

  // Feeds one run in arrival (bag) order, paced to the recorded timing.
  void Feed(const Data& d, size_t start_scan) {
    struct Ev { double tb; int kind; size_t i; };
    std::vector<Ev> ev;
    for (size_t i = start_scan; i < d.scans.size(); ++i) ev.push_back({d.scans[i].tb, 1, i});
    if (use_imu_) for (size_t i = 0; i < d.imu.size(); ++i) ev.push_back({d.imu[i].tb, 0, i});
    std::stable_sort(ev.begin(), ev.end(), [](const Ev& x, const Ev& y) { return x.tb < y.tb || (x.tb == y.tb && x.kind < y.kind); });
    const auto w0 = Clock::now();
    const double t0 = ev.front().tb;
    std::vector<double> bearing(d.nb);
    for (uint32_t i = 0; i < d.nb; ++i) bearing[i] = (d.amin + d.ainc * i) * 180.0 / M_PI;
    double next_metrics = 0;
    for (const auto& e : ev) {
      if (rate_ > 0) std::this_thread::sleep_until(w0 + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>((e.tb - t0) / rate_)));
      call_start_ = Clock::now();
      if (e.kind == 1) {
        const Scan& s = d.scans[e.i];
        auto msg = std::make_shared<sensor_msgs::msg::LaserScan>();
        msg->header.stamp = RosTime(s.th + time_offset_ + scan_time_offset_);
        msg->header.frame_id = "laser";
        msg->angle_min = d.amin; msg->angle_max = d.amax; msg->angle_increment = d.ainc;
        msg->time_increment = d.tinc; msg->scan_time = d.tscan; msg->range_min = d.rmin; msg->range_max = d.rmax;
        msg->ranges = s.r;
        if (floor_mask_)
          for (uint32_t i = 0; i < d.nb; ++i)
            if (bearing[i] >= -45.0 && bearing[i] <= 90.0 && msg->ranges[i] < 5.0f) msg->ranges[i] = std::nanf("");
        bridge_->HandleLaserScanMessage("scan", msg);
        fed_t_ = s.th;
        ++scans_fed_;
      } else {
        const Imu& m = d.imu[e.i];
        auto msg = std::make_shared<sensor_msgs::msg::Imu>();
        msg->header.stamp = RosTime(m.th + time_offset_);
        msg->header.frame_id = "vesc_imu";
        msg->linear_acceleration.x = m.v[0]; msg->linear_acceleration.y = m.v[1]; msg->linear_acceleration.z = m.v[2];
        msg->angular_velocity.x = m.v[3]; msg->angular_velocity.y = m.v[4]; msg->angular_velocity.z = m.v[5];
        msg->orientation.x = m.v[6]; msg->orientation.y = m.v[7]; msg->orientation.z = m.v[8]; msg->orientation.w = m.v[9];
        bridge_->HandleImuMessage("imu", msg);
      }
      const double dt = std::chrono::duration<double>(Clock::now() - call_start_).count();
      fg_total_s_ += dt;
      fg_max_s_ = std::max(fg_max_s_, dt);
      if (e.tb - t0 >= next_metrics) {
        SnapshotMetrics(e.tb);
        next_metrics += 0.5;
      }
    }
    behind_s_ = std::chrono::duration<double>(Clock::now() - w0).count() - (ev.back().tb - t0) / std::max(rate_, 1e-9);
  }

  void SnapshotMetrics(double t) {
    std::lock_guard<std::mutex> l(factory_.mu);
    if (metric_keys_.empty())
      for (const auto& kv : factory_.all) metric_keys_.push_back(kv.first);
    std::vector<double> v;
    for (const auto& k : metric_keys_) {
      Rec* r = factory_.all.at(k);
      std::lock_guard<std::mutex> l2(r->m);
      v.push_back(r->value);
      v.push_back(static_cast<double>(r->count));
    }
    snaps_.push_back({t, Wall()});
    snap_vals_.push_back(v);
  }

  void WriteOutputs(const std::string& extra_json) {
    {
      std::ofstream f(out_ + ".poses.csv");
      f << "t,x,y,yaw,lx,ly,lyaw,mx,my,myaw,fg_ms,wall_s,inserted\n";
      f.precision(15);
      for (const auto& r : rows_)
        f << r.t << ',' << r.x << ',' << r.y << ',' << r.yaw << ',' << r.lx << ',' << r.ly << ',' << r.lyaw << ',' << r.mx
          << ',' << r.my << ',' << r.myaw << ',' << r.fg_ms << ',' << r.wall_s << ',' << r.inserted << '\n';
    }
    {
      std::lock_guard<std::mutex> l(opt_mu_);
      std::ofstream f(out_ + ".opt.csv");
      f << "wall_s,fed_t,last_node,n\n";
      f.precision(15);
      for (const auto& r : opt_) f << r.wall_s << ',' << r.fed_t << ',' << r.last_node << ',' << r.n << '\n';
    }
    {
      std::ofstream f(out_ + ".metrics.csv");
      f.precision(12);
      f << "t,wall_s";
      for (const auto& k : metric_keys_) f << ',' << k << "#value," << k << "#count";
      f << '\n';
      for (size_t i = 0; i < snaps_.size(); ++i) {
        f << snaps_[i].first << ',' << snaps_[i].second;
        for (double v : snap_vals_[i]) f << ',' << v;
        f << '\n';
      }
    }
    {
      // histogram observations (e.g. constraint scores, local scan matcher scores)
      std::lock_guard<std::mutex> l(factory_.mu);
      std::ofstream f(out_ + ".hist.csv");
      f << "metric,value\n";
      for (const auto& kv : factory_.all) {
        std::lock_guard<std::mutex> l2(kv.second->m);
        for (double v : kv.second->obs) f << kv.first << ',' << v << '\n';
      }
    }
    std::ofstream f(out_ + ".stats.json");
    f << "{\n \"results\": " << rows_.size() << ",\n \"scans_fed\": " << scans_fed_ << ",\n \"optimizations\": " << opt_.size()
      << ",\n \"fg_total_s\": " << Json(fg_total_s_) << ",\n \"fg_max_s\": " << Json(fg_max_s_) << ",\n \"cpu_s\": " << Json(CpuSeconds())
      << ",\n \"cpu_after_load_s\": " << Json(cpu_after_load_) << ",\n \"wall_s\": " << Json(Wall())
      << ",\n \"behind_realtime_at_end_s\": " << Json(behind_s_) << ",\n \"rate\": " << Json(rate_)
      << ",\n \"imu_yaw_deg\": " << Json(imu_yaw_ * 180 / M_PI) << ",\n \"time_offset_s\": " << Json(time_offset_)
      << ",\n \"scan_time_offset_s\": " << Json(scan_time_offset_)
      << ",\n \"floor_mask\": " << (floor_mask_ ? "true" : "false")
      << ",\n \"tracking_frame\": \"" << tracking_frame_ << "\",\n \"num_background_threads\": "
      << node_options_.map_builder_options.num_background_threads()
      << ",\n \"first_node_of_trajectory0\": [" << Json(first_node_.translation().x()) << ", " << Json(first_node_.translation().y())
      << ", " << Json(first_node_.rotation().angle()) << "]" << extra_json << "\n}\n";
  }

  std::map<std::string, std::string> a_;
  cartographer_ros::NodeOptions node_options_;
  cartographer_ros::TrajectoryOptions traj_options_;
  double rate_ = 1.0, imu_yaw_ = 0.0, time_offset_ = 0.0, scan_time_offset_ = 0.0;
  bool floor_mask_ = false, use_imu_ = true;
  std::string out_, tracking_frame_;
  RecFactory factory_;
  std::unique_ptr<carto::mapping::MapBuilderInterface> map_builder_;
  std::shared_ptr<rclcpp::Clock> clock_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<cartographer_ros::SensorBridge> bridge_;
  Clock::time_point wall0_, call_start_;
  std::atomic<double> fed_t_{0.0};
  std::atomic<int> active_traj_{-1};
  std::vector<PoseRow> rows_;
  std::mutex opt_mu_;
  std::vector<OptRow> opt_;
  std::vector<std::string> metric_keys_;
  std::vector<std::pair<double, double>> snaps_;
  std::vector<std::vector<double>> snap_vals_;
  long scans_fed_ = 0;
  double fg_total_s_ = 0, fg_max_s_ = 0, behind_s_ = 0, cpu_after_load_ = 0;
  Rigid2d first_node_ = Rigid2d::Identity();
};

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = true;
  CHECK_GE(argc, 2) << "usage: carto_runner map|loc --key value ...";
  const std::string mode = argv[1];
  const auto a = ParseArgs(argc, argv);
  Runner R(a);
  if (mode == "loc") {
    {
      carto::io::ProtoStreamReader stream(a.at("pbstream"));
      R.map_builder_->LoadState(&stream, true /* frozen, as -load_state_filename with load_frozen_state=true */);
    }
    const double idle_s = R.WaitIdle(120.0);
    R.cpu_after_load_ = CpuSeconds();
    LOG(INFO) << "state loaded, pose graph idle after " << idle_s << " s";
    const Data d = ReadData(a.at("data"));
    const size_t start = a.count("start_scan") ? std::stoul(a.at("start_scan")) : 0;
    const int tid = R.StartTrajectory(true, Nums(a.at("init")));
    LOG(INFO) << "localization trajectory " << tid << ", " << d.scans.size() << " scans";
    R.Feed(d, start);
    R.map_builder_->FinishTrajectory(tid);
    R.WriteOutputs(",\n \"trajectory_id\": " + std::to_string(tid));
    std::fflush(nullptr);
    std::_Exit(0);   // do not wait for the pose graph queue: the per-scan poses are what the car had online
  }
  CHECK(mode == "map") << "unknown mode " << mode;
  const auto runs = Split(a.at("runs"), ',');
  const auto inits = Split(a.at("inits"), ';');
  CHECK_EQ(runs.size(), inits.size());
  std::vector<int> tids;
  for (size_t k = 0; k < runs.size(); ++k) {
    const Data d = ReadData(runs[k]);
    const int tid = R.StartTrajectory(k > 0, Nums(inits[k]));
    LOG(INFO) << "mapping trajectory " << tid << " <- " << runs[k];
    R.Feed(d, 0);
    R.map_builder_->FinishTrajectory(tid);
    tids.push_back(tid);
  }
  const double t_fin = R.Wall();
  R.map_builder_->pose_graph()->RunFinalOptimization();
  const double final_s = R.Wall() - t_fin;
  CHECK(R.map_builder_->SerializeStateToFile(true /* include_unfinished_submaps, as finish_map.py */, R.out_ + ".pbstream"));
  {
    std::ofstream f(R.out_ + ".nodes.csv");
    f << "traj,node,t,x,y,yaw\n";
    f.precision(15);
    const auto nodes = R.map_builder_->pose_graph()->GetTrajectoryNodePoses();
    for (const auto& n : nodes) {
      if (!n.data.constant_pose_data.has_value()) continue;
      const Rigid2d g = carto::transform::Project2D(n.data.global_pose);
      f << n.id.trajectory_id << ',' << n.id.node_index << ',' << cartographer_ros::ToRos(n.data.constant_pose_data->time).seconds()
        << ',' << g.translation().x() << ',' << g.translation().y() << ',' << g.rotation().angle() << '\n';
    }
    std::ofstream c(R.out_ + ".constraints.csv");
    c << "submap_traj,submap,node_traj,node,tag\n";
    for (const auto& k : R.map_builder_->pose_graph()->constraints())
      c << k.submap_id.trajectory_id << ',' << k.submap_id.submap_index << ',' << k.node_id.trajectory_id << ','
        << k.node_id.node_index << ',' << (k.tag == carto::mapping::PoseGraphInterface::Constraint::INTER_SUBMAP ? "inter" : "intra") << '\n';
  }
  R.WriteOutputs(",\n \"final_optimization_s\": " + Json(final_s));
  std::fflush(nullptr);
  std::_Exit(0);
}

// Minimal stand-ins for the ROS 2 headers detect.cpp includes, so that the ORIGINAL detect.cpp,
// grid_filter.cpp and frenet_conversion.cc compile unmodified without ROS. Publishers store the
// last message. tf2 math follows tf2's Matrix3x3::setRotation and Transform::operator*.
#pragma once
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace stub { inline std::string share_dir; }
namespace ament_index_cpp {
inline std::string get_package_share_directory(const std::string &) { return stub::share_dir; }
}

namespace rclcpp {
struct Time {
  double t{0};
  double seconds() const { return t; }
};
struct Duration {
  static Duration from_seconds(double) { return {}; }
};
struct Clock {
  Time now() { return {}; }
  using SharedPtr = std::shared_ptr<Clock>;
};
struct Logger {};
inline Logger get_logger(const std::string &) { return {}; }
struct SensorDataQoS {};
enum class ParameterType { PARAMETER_NOT_SET, PARAMETER_BOOL, PARAMETER_INTEGER, PARAMETER_DOUBLE, PARAMETER_STRING };
struct ParameterValue {
  double d;
  explicit ParameterValue(double v) : d(v) {}
};
struct Parameter {
  std::string name;
  ParameterType type{ParameterType::PARAMETER_DOUBLE};
  double d{0};
  bool b{false};
  std::string s;
  const std::string &get_name() const { return name; }
  ParameterType get_type() const { return type; }
  long as_int() const { return static_cast<long>(d); }
  double as_double() const { return d; }
  bool as_bool() const { return b; }
};
template <class T> struct Subscription { using SharedPtr = std::shared_ptr<Subscription<T>>; };
template <class T> struct Publisher {
  using SharedPtr = std::shared_ptr<Publisher<T>>;
  T last;
  int count{0};
  void publish(const T &m) { last = m; ++count; }
};
struct TimerBase { using SharedPtr = std::shared_ptr<TimerBase>; };
}  // namespace rclcpp

namespace rcl_interfaces { namespace msg {
struct ParameterDescriptor { bool dynamic_typing{false}; };
struct SetParametersResult { bool successful{false}; };
}}

namespace stub {
inline std::map<std::string, rclcpp::Parameter> overrides;
}

namespace rclcpp {
class Node {
 public:
  struct OnSetParametersCallbackHandle { using SharedPtr = std::shared_ptr<OnSetParametersCallbackHandle>; };
  using OnSetParametersCallbackType =
      std::function<rcl_interfaces::msg::SetParametersResult(const std::vector<Parameter> &)>;
  explicit Node(const std::string &) : clock_(std::make_shared<Clock>()) {}
  virtual ~Node() = default;
  template <class T> T declare_parameter(const std::string &name, const T &def);
  void declare_parameter(const std::string &name, const ParameterValue &def, const rcl_interfaces::msg::ParameterDescriptor &) {
    auto it = stub::overrides.find(name);
    if (it != stub::overrides.end()) { params_[name] = it->second; return; }
    Parameter p; p.name = name; p.d = def.d; params_[name] = p;
  }
  Parameter get_parameter(const std::string &name) { return params_.at(name); }
  Clock::SharedPtr get_clock() { return clock_; }
  Logger get_logger() { return {}; }
  template <class T> typename Publisher<T>::SharedPtr create_publisher(const std::string &, int) {
    return std::make_shared<Publisher<T>>();
  }
  template <class T, class Q, class F> typename Subscription<T>::SharedPtr create_subscription(const std::string &, const Q &, F &&) {
    return std::make_shared<Subscription<T>>();
  }
  template <class D, class F> TimerBase::SharedPtr create_wall_timer(D, F &&) { return std::make_shared<TimerBase>(); }
  template <class F> OnSetParametersCallbackHandle::SharedPtr add_on_set_parameters_callback(F &&) {
    return std::make_shared<OnSetParametersCallbackHandle>();
  }
 private:
  Clock::SharedPtr clock_;
  std::map<std::string, Parameter> params_;
};
template <> inline bool Node::declare_parameter<bool>(const std::string &name, const bool &def) {
  auto it = stub::overrides.find(name);
  return it != stub::overrides.end() ? it->second.b : def;
}
template <> inline std::string Node::declare_parameter<std::string>(const std::string &name, const std::string &def) {
  auto it = stub::overrides.find(name);
  return it != stub::overrides.end() ? it->second.s : def;
}
inline void init(int, char **) {}
inline void shutdown() {}
template <class T> void spin(T) {}
}  // namespace rclcpp

#define RCLCPP_INFO(...) do {} while (0)
#define RCLCPP_WARN(...) do {} while (0)
#define RCLCPP_ERROR(...) do {} while (0)

namespace tf2 {
struct TransformException : std::runtime_error { using std::runtime_error::runtime_error; };
inline const int TimePointZero = 0;
inline int durationFromSec(double) { return 0; }
class Vector3 {
 public:
  double v[3]{0, 0, 0};
  Vector3() = default;
  Vector3(double x, double y, double z) : v{x, y, z} {}
  double x() const { return v[0]; }
  double y() const { return v[1]; }
  double z() const { return v[2]; }
  double dot(const Vector3 &o) const { return v[0] * o.v[0] + v[1] * o.v[1] + v[2] * o.v[2]; }
};
class Quaternion {
 public:
  double q[4]{0, 0, 0, 1};
  Quaternion() = default;
  Quaternion(double x, double y, double z, double w) : q{x, y, z, w} {}
  double x() const { return q[0]; }
  double y() const { return q[1]; }
  double z() const { return q[2]; }
  double w() const { return q[3]; }
  void setRPY(double, double, double) {}  // only used for markers
};
class Transform {
 public:
  Vector3 row[3];
  Vector3 origin;
  Transform(const Quaternion &q, const Vector3 &c) : origin(c) {
    double d = q.x() * q.x() + q.y() * q.y() + q.z() * q.z() + q.w() * q.w();
    double s = 2.0 / d;
    double xs = q.x() * s, ys = q.y() * s, zs = q.z() * s;
    double wx = q.w() * xs, wy = q.w() * ys, wz = q.w() * zs;
    double xx = q.x() * xs, xy = q.x() * ys, xz = q.x() * zs;
    double yy = q.y() * ys, yz = q.y() * zs, zz = q.z() * zs;
    row[0] = Vector3(1.0 - (yy + zz), xy - wz, xz + wy);
    row[1] = Vector3(xy + wz, 1.0 - (xx + zz), yz - wx);
    row[2] = Vector3(xz - wy, yz + wx, 1.0 - (xx + yy));
  }
  Vector3 operator*(const Vector3 &x) const {
    return Vector3(row[0].dot(x) + origin.x(), row[1].dot(x) + origin.y(), row[2].dot(x) + origin.z());
  }
};
}  // namespace tf2

namespace geometry_msgs { namespace msg {
struct Point { double x{0}, y{0}, z{0}; };
struct Quaternion { double x{0}, y{0}, z{0}, w{1}; };
struct Pose { Point position; Quaternion orientation; };
struct Vector3 { double x{0}, y{0}, z{0}; };
struct Trans { Vector3 translation; Quaternion rotation; };
struct TransformStamped { Trans transform; };
}}

namespace tf2_ros {
class Buffer {
 public:
  template <class C> explicit Buffer(C) {}
  geometry_msgs::msg::TransformStamped current;
  bool available{true};
  template <class T, class D>
  geometry_msgs::msg::TransformStamped lookupTransform(const std::string &, const std::string &, T, D) {
    if (!available) throw tf2::TransformException("no transform");
    return current;
  }
};
struct TransformListener { explicit TransformListener(Buffer &) {} };
}  // namespace tf2_ros

struct StubHeader { std::string frame_id; rclcpp::Time stamp; };

namespace sensor_msgs { namespace msg {
struct LaserScan {
  using ConstSharedPtr = std::shared_ptr<const LaserScan>;
  float angle_min{0}, angle_increment{0};
  std::vector<float> ranges;
};
struct PointCloud2 { StubHeader header; unsigned height{0}, width{0}; };
}
struct PointCloud2Modifier {
  explicit PointCloud2Modifier(msg::PointCloud2 &) {}
  void setPointCloud2FieldsByString(int, const char *) {}
  void resize(size_t) {}
};
template <class T> struct PointCloud2Iterator {
  T value{};
  PointCloud2Iterator(msg::PointCloud2 &, const char *) {}
  T &operator*() { return value; }
  PointCloud2Iterator &operator++() { return *this; }
};
}  // namespace sensor_msgs

namespace nav_msgs { namespace msg {
struct Odometry { using ConstSharedPtr = std::shared_ptr<const Odometry>; };
}}
namespace std_msgs { namespace msg { struct Float32 { float data{0}; }; }}

namespace visualization_msgs { namespace msg {
struct Marker {
  enum { ADD = 0, DELETEALL = 3, SPHERE = 2, CUBE = 1 };
  StubHeader header;
  int id{0}, type{0}, action{0};
  rclcpp::Duration lifetime;
  struct { double x, y, z; } scale{};
  struct { float r, g, b, a; } color{};
  geometry_msgs::msg::Pose pose;
};
struct MarkerArray { std::vector<Marker> markers; };
}}

namespace f110_msgs { namespace msg {
struct Wpnt {
  int id{0};
  double s_m{0}, d_m{0}, x_m{0}, y_m{0}, d_right{0}, d_left{0}, psi_rad{0}, kappa_radpm{0}, vx_mps{0}, ax_mps2{0};
};
struct WpntArray { using ConstSharedPtr = std::shared_ptr<const WpntArray>; std::vector<Wpnt> wpnts; };
struct Obstacle {
  int id{0};
  double s_start{0}, s_end{0}, d_right{0}, d_left{0}, s_center{0}, d_center{0}, size{0};
};
struct ObstacleArray { StubHeader header; std::vector<Obstacle> obstacles; };
}}

// yaml-cpp: reads flow-style `origin: [..]` and `resolution:`, which the harness's map yaml uses.
namespace YAML {
class Node {
 public:
  std::map<std::string, std::shared_ptr<Node>> kids;
  std::vector<double> seq;
  double num{0};
  bool defined{true};
  Node() = default;
  Node(const Node &) = default;
  Node &operator=(const Node &) = default;
  template <class T, class = std::enable_if_t<std::is_arithmetic<T>::value>> Node &operator=(T v) { num = static_cast<double>(v); return *this; }
  explicit operator bool() const { return defined; }
  Node &operator[](const std::string &k) {
    auto &p = kids[k];
    if (!p) p = std::make_shared<Node>();
    return *p;
  }
  template <class T> T as() const;
};
template <> inline double Node::as<double>() const { return num; }
template <> inline std::vector<double> Node::as<std::vector<double>>() const { return seq; }
inline Node LoadFile(const std::string &path) {
  std::ifstream f(path);
  if (!f.good()) throw std::runtime_error("cannot open " + path);
  Node root; std::string line;
  while (std::getline(f, line)) {
    auto c = line.find(':');
    if (c == std::string::npos) continue;
    std::string key = line.substr(0, c), rest = line.substr(c + 1);
    Node &n = root[key];
    auto lb = rest.find('[');
    if (lb != std::string::npos) {
      std::stringstream ss(rest.substr(lb + 1, rest.find(']') - lb - 1));
      std::string tok;
      while (std::getline(ss, tok, ',')) n.seq.push_back(std::stod(tok));
    } else {
      try { n.num = std::stod(rest); } catch (...) {}
    }
  }
  return root;
}
inline Node Load(std::ifstream &) { return Node(); }
inline std::ostream &operator<<(std::ostream &o, const Node &) { return o; }
}  // namespace YAML

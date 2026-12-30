#pragma once
#include <sensor_msgs/msg/laser_scan.hpp>
#include <memory>
#include <string>
namespace ch4 {
using Scan = sensor_msgs::msg::LaserScan;
struct Pose {double x, y, yaw;};
enum class Mode {Ray, KF, Full, NoMotion, NoRecovery, NoMemory};
inline const std::string names[]={"naive_ray","cluster_kf","ours","ours_no_motion","ours_no_recovery","ours_no_stop_memory"};
Mode parse(const std::string &);
struct Output {Scan scan; bool fallback=false;};
class Filter {
  struct State;
  std::unique_ptr<State> s;
public:
  explicit Filter(Mode);
  ~Filter();
  Output process(const Scan &, Pose laser_in_map);
};
}

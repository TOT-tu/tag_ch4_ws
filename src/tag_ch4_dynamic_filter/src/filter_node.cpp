#include "tag_ch4_dynamic_filter/core.hpp"
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <cinttypes>

class StaticScan : public rclcpp::Node {
  ch4::Filter filter;
  tf2_ros::Buffer buffer;
  tf2_ros::TransformListener listener;
  rclcpp::Publisher<ch4::Scan>::SharedPtr pub;
  rclcpp::Subscription<ch4::Scan>::SharedPtr sub;
  const std::string target;
  const rclcpp::Duration timeout;
  bool ready=false;
  uint64_t total=0, bootstrap=0, post=0, fallback=0, removed=0;
public:
  StaticScan():Node("tag_ch4_dynamic_filter"),
      filter(ch4::parse(declare_parameter<std::string>("strategy","ours"))),
      buffer(get_clock()),listener(buffer),
      target(declare_parameter<std::string>("target_frame","map")),
      timeout(rclcpp::Duration::from_seconds(declare_parameter("tf_timeout_sec",.05))) {
    auto input=declare_parameter<std::string>("input_topic","/scan");
    auto output=declare_parameter<std::string>("output_topic","/scan_static");
    RCLCPP_INFO(get_logger(),"strategy=%s use_sim_time=%s %s -> %s target=%s timeout=%.3f",
      get_parameter("strategy").as_string().c_str(),get_parameter("use_sim_time").as_bool()?"true":"false",
      input.c_str(),output.c_str(),target.c_str(),timeout.seconds());
    pub=create_publisher<ch4::Scan>(output,rclcpp::SensorDataQoS());
    sub=create_subscription<ch4::Scan>(input,rclcpp::SensorDataQoS(),
      [this](ch4::Scan::ConstSharedPtr scan){
        ++total;
        try {
          auto tr=buffer.lookupTransform(target,scan->header.frame_id,
              rclcpp::Time(scan->header.stamp),timeout).transform;
          ready=true;
          auto q=tr.rotation;
          double roll,pitch,yaw;
          tf2::Matrix3x3(tf2::Quaternion(q.x,q.y,q.z,q.w)).getRPY(roll,pitch,yaw);
          auto result=filter.process(*scan,{tr.translation.x,tr.translation.y,yaw});
          fallback+=result.fallback;
          for(size_t i=0;i<scan->ranges.size();++i)
            removed+=std::isfinite(scan->ranges[i]) && std::isnan(result.scan.ranges[i]);
          pub->publish(result.scan);
        } catch(const tf2::TransformException &ex) {
          if (ready) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Scan TF fallback: %s", ex.what());
          ++(ready?post:bootstrap);
          pub->publish(*scan);
        }
        if(total%200==0) report("periodic");
      });
  }
  void report(const char *phase) {
    std::fprintf(stderr,"%s total_frames=%" PRIu64 " bootstrap_tf_fallback_frames=%" PRIu64
      " post_bootstrap_tf_fallback_frames=%" PRIu64 " core_fallback_frames=%" PRIu64
      " masked_beams=%" PRIu64 "\n",phase,total,bootstrap,post,fallback,removed);
    std::fflush(stderr);
  }
};
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<StaticScan>();
  rclcpp::spin(node);
  node->report("final");
  rclcpp::shutdown();
}

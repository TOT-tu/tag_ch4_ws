#include "tag_ch4_dynamic_filter/core.hpp"
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/LinearMath/Matrix3x3.h>

class StaticScan : public rclcpp::Node {
  ch4::Filter filter;
  tf2_ros::Buffer buffer;
  tf2_ros::TransformListener listener;
  rclcpp::Publisher<ch4::Scan>::SharedPtr pub;
  rclcpp::Subscription<ch4::Scan>::SharedPtr sub;
public:
  StaticScan():Node("tag_ch4_dynamic_filter"),
      filter(ch4::parse(declare_parameter<std::string>("strategy","ours"))),
      buffer(get_clock()),listener(buffer) {
    pub=create_publisher<ch4::Scan>("/scan_static",rclcpp::SensorDataQoS());
    sub=create_subscription<ch4::Scan>("/scan",rclcpp::SensorDataQoS(),
      [this](ch4::Scan::ConstSharedPtr scan){
        try {
          auto tr=buffer.lookupTransform("map",scan->header.frame_id,
              rclcpp::Time(scan->header.stamp),rclcpp::Duration::from_seconds(.025)).transform;
          auto q=tr.rotation;
          double roll,pitch,yaw;
          tf2::Matrix3x3(tf2::Quaternion(q.x,q.y,q.z,q.w)).getRPY(roll,pitch,yaw);
          pub->publish(filter.process(*scan,{tr.translation.x,tr.translation.y,yaw}).scan);
        } catch(const tf2::TransformException &ex) {
          RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Raw bootstrap: %s",ex.what());
          pub->publish(*scan);
        }
      });
  }
};
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<StaticScan>());
  rclcpp::shutdown();
}

#ifndef KINECT_ROS2__KINECT_ROS2_COMPONENT_HPP_
#define KINECT_ROS2__KINECT_ROS2_COMPONENT_HPP_

extern "C"
{
  #include "libfreenect/libfreenect.h"
}
#include "rclcpp/rclcpp.hpp"
#include "camera_info_manager/camera_info_manager.hpp"
#include "image_transport/image_transport.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "cv_bridge/cv_bridge.hpp"

namespace kinect_ros2
{

class KinectRosComponent : public rclcpp::Node
{
public:
  KinectRosComponent(const rclcpp::NodeOptions & options);
  ~KinectRosComponent();

private:
  freenect_context * fn_ctx_;
  freenect_device * fn_dev_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time start_time_;
  rclcpp::Time last_depth_publish_;
  rclcpp::Time last_recovery_attempt_;
  bool depth_seen_{false};
  int freenect_event_timeout_ms_{2};
  double frame_watchdog_sec_{2.0};
  bool auto_recover_streams_{true};
  double recovery_no_frame_sec_{6.0};
  double recovery_cooldown_sec_{8.0};
  bool enable_rgb_{true};
  bool depth_stream_started_{false};
  bool rgb_stream_started_{false};

  std::shared_ptr<camera_info_manager::CameraInfoManager> rgb_info_manager_, depth_info_manager_;
  sensor_msgs::msg::CameraInfo rgb_info_, depth_info_;

  image_transport::CameraPublisher depth_pub_, rgb_pub_;

  static void depth_cb(freenect_device * dev, void * depth_ptr, uint32_t timestamp);
  static void rgb_cb(freenect_device * dev, void * rgb_ptr, uint32_t timestamp);

  void timer_callback();
  void restart_streams();
};

}
#endif  // KINECT_ROS2__KINECT_ROS2_COMPONENT_HPP_

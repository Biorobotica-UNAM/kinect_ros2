#include "kinect_ros2/kinect_ros2_component.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <sys/time.h>

using namespace std::chrono_literals;

namespace kinect_ros2
{
static cv::Mat _depth_image(cv::Mat::zeros(cv::Size(640, 480), CV_16UC1));
static cv::Mat _rgb_image(cv::Mat::zeros(cv::Size(640, 480), CV_8UC3));

static uint16_t * _freenect_depth_pointer = nullptr;
static uint8_t * _freenect_rgb_pointer = nullptr;

static bool _depth_flag;
static bool _rgb_flag;

KinectRosComponent::KinectRosComponent(const rclcpp::NodeOptions & options)
: Node("kinect_ros2", options)
{
  declare_parameter<int>("freenect_event_timeout_ms", 2);
  declare_parameter<double>("frame_watchdog_sec", 2.0);
  declare_parameter<bool>("auto_recover_streams", true);
  declare_parameter<double>("recovery_no_frame_sec", 6.0);
  declare_parameter<double>("recovery_cooldown_sec", 8.0);
  get_parameter("freenect_event_timeout_ms", freenect_event_timeout_ms_);
  get_parameter("frame_watchdog_sec", frame_watchdog_sec_);
  get_parameter("auto_recover_streams", auto_recover_streams_);
  get_parameter("recovery_no_frame_sec", recovery_no_frame_sec_);
  get_parameter("recovery_cooldown_sec", recovery_cooldown_sec_);
  freenect_event_timeout_ms_ = std::clamp(freenect_event_timeout_ms_, 0, 100);
  frame_watchdog_sec_ = std::max(0.5, frame_watchdog_sec_);
  recovery_no_frame_sec_ = std::max(frame_watchdog_sec_, recovery_no_frame_sec_);
  recovery_cooldown_sec_ = std::max(1.0, recovery_cooldown_sec_);
  start_time_ = now();
  last_depth_publish_ = start_time_;
  last_recovery_attempt_ = start_time_;

  timer_ = create_wall_timer(1ms, std::bind(&KinectRosComponent::timer_callback, this));
  
  std::string pkg_share = ament_index_cpp::get_package_share_directory("kinect_ros2");

  //todo: use parameters
  depth_info_manager_ = std::make_shared<camera_info_manager::CameraInfoManager>(
    this, "kinect",
    "file://" + pkg_share + "/cfg/calibration_depth.yaml");

  rgb_info_manager_ = std::make_shared<camera_info_manager::CameraInfoManager>(
    this, "kinect",
    "file://" + pkg_share + "/cfg/calibration_rgb.yaml");

  // Mantener Image y CameraInfo en el mismo frame evita que depth_image_proc
  // genere nubes con un frame distinto al que realmente publica el Kinect.
  rgb_info_ = rgb_info_manager_->getCameraInfo();
  rgb_info_.header.frame_id = "camera_link";
  depth_info_ = depth_info_manager_->getCameraInfo();
  depth_info_.header.frame_id = "camera_link";

  depth_pub_ = image_transport::create_camera_publisher(this, "depth/image_raw");
  rgb_pub_ = image_transport::create_camera_publisher(this, "image_raw");

  int ret = freenect_init(&fn_ctx_, NULL);
  if (ret < 0) {
    RCLCPP_ERROR(get_logger(), "ERROR INIT");
    rclcpp::shutdown();
  }

  freenect_set_log_level(fn_ctx_, FREENECT_LOG_FATAL);
  freenect_select_subdevices(fn_ctx_, FREENECT_DEVICE_CAMERA);

  int num_devices = ret = freenect_num_devices(fn_ctx_);
  if (ret < 0) {
    RCLCPP_ERROR(get_logger(), "FREENECT - ERROR GET DEVICES");
    rclcpp::shutdown();
  }
  if (num_devices == 0) {
    RCLCPP_ERROR(get_logger(), "FREENECT - NO DEVICES");
    freenect_shutdown(fn_ctx_);
    rclcpp::shutdown();
  }
  ret = freenect_open_device(fn_ctx_, &fn_dev_, 0);
  if (ret < 0) {
    freenect_shutdown(fn_ctx_);
    RCLCPP_ERROR(get_logger(), "FREENECT - ERROR OPEN");
    rclcpp::shutdown();
  }
  ret =
    freenect_set_depth_mode(
    fn_dev_, freenect_find_depth_mode(
      FREENECT_RESOLUTION_MEDIUM,
      FREENECT_DEPTH_MM));
  if (ret < 0) {
    freenect_shutdown(fn_ctx_);
    RCLCPP_ERROR(get_logger(), "FREENECT - ERROR SET DEPTH");
    rclcpp::shutdown();
  }

  freenect_set_depth_callback(fn_dev_, depth_cb);
  freenect_set_video_callback(fn_dev_, rgb_cb);

  ret = freenect_start_depth(fn_dev_);
  if (ret < 0) {
    freenect_shutdown(fn_ctx_);
    RCLCPP_ERROR(get_logger(), "FREENECT - ERROR START DEPTH");
    rclcpp::shutdown();
  }

  ret = freenect_start_video(fn_dev_);
  if (ret < 0) {
    freenect_shutdown(fn_ctx_);
    RCLCPP_ERROR(get_logger(), "FREENECT - ERROR START RGB");
    rclcpp::shutdown();
  }
}

KinectRosComponent::~KinectRosComponent()
{
  RCLCPP_INFO(get_logger(), "stoping kinnect");
  freenect_stop_depth(fn_dev_);
  freenect_stop_video(fn_dev_);
  freenect_close_device(fn_dev_);
  freenect_shutdown(fn_ctx_);
}


/* The freenect lib stores the depth data in a static region of the memory, so the best way to
create a cv::Mat is passing the pointer of that region, avoiding the need of copying the data
to a new cv::Mat. This way, the callback only used to set a flag that indicates that a new image
has arrived. The flag is unset when a msg is published */
void KinectRosComponent::depth_cb(freenect_device * dev, void * depth_ptr, uint32_t timestamp)
{
  if (_depth_flag) {
    return;
  }

  if (_freenect_depth_pointer != (uint16_t *)depth_ptr) {
    _depth_image = cv::Mat(480, 640, CV_16UC1, depth_ptr);
    _freenect_depth_pointer = (uint16_t *)depth_ptr;
  }

  _depth_flag = true;
}

void KinectRosComponent::rgb_cb(freenect_device * dev, void * rgb_ptr, uint32_t timestamp)
{
  if (_rgb_flag) {
    return;
  }

  if (_freenect_rgb_pointer != (uint8_t *)rgb_ptr) {
    _rgb_image = cv::Mat(480, 640, CV_8UC3, rgb_ptr);
    _freenect_rgb_pointer = (uint8_t *)rgb_ptr;
  }

  _rgb_flag = true;
}

void KinectRosComponent::timer_callback()
{
  timeval timeout;
  timeout.tv_sec = freenect_event_timeout_ms_ / 1000;
  timeout.tv_usec = (freenect_event_timeout_ms_ % 1000) * 1000;

  // freenect_process_events() puede quedarse esperando eventos USB cuando el
  // Kinect tarda en arrancar o el bus esta saturado. Con timeout acotado el
  // timer no se queda bloqueado muchos segundos y podemos diagnosticar si no
  // llegan frames de profundidad.
  const int ret = freenect_process_events_timeout(fn_ctx_, &timeout);
  if (ret < 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "KinectRos.-> freenect_process_events_timeout returned %d", ret);
  }

  auto header = std_msgs::msg::Header();
  header.frame_id = "camera_link";
  // Usar el tiempo actual en cada frame. Publicar stamp=0 hace que RViz/TF y
  // depth_image_proc parezcan congelados o usen transformaciones incorrectas.
  const auto stamp_time = now();
  header.stamp = stamp_time;

  if (_depth_flag) {
    //convert 16bit to 8bit mono
    // cv::Mat depth_8UC1(_depth_image, CV_16UC1);
    // depth_8UC1.convertTo(depth_8UC1, CV_8UC1);

    // CameraInfo debe llevar exactamente el mismo header que la imagen de
    // profundidad para que el componente PointCloudXyzNode sincronice bien.
    depth_info_.header = header;
    auto msg = cv_bridge::CvImage(header, "16UC1", _depth_image).toImageMsg();
    depth_pub_.publish(*msg, depth_info_);
    if (!depth_seen_) {
      RCLCPP_INFO(
        get_logger(),
        "KinectRos.-> First depth frame after %.3f s",
        (stamp_time - start_time_).seconds());
      depth_seen_ = true;
    }
    last_depth_publish_ = stamp_time;

    // cv::imshow("Depth", _depth_image);
    // cv::waitKey(1);
    _depth_flag = false;
  }

  if ((stamp_time - last_depth_publish_).seconds() > frame_watchdog_sec_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "KinectRos.-> No depth frames for %.2f s. Check Kinect USB/power, duplicated drivers, or CPU load.",
      (stamp_time - last_depth_publish_).seconds());
  }

  if (auto_recover_streams_ &&
      (stamp_time - last_depth_publish_).seconds() > recovery_no_frame_sec_ &&
      (stamp_time - last_recovery_attempt_).seconds() > recovery_cooldown_sec_) {
    last_recovery_attempt_ = stamp_time;
    restart_streams();
  }

  if (_rgb_flag) {
    // Mismo criterio para RGB: timestamp real y frame consistente con el sensor.
    rgb_info_.header = header;
    auto msg = cv_bridge::CvImage(header, "rgb8", _rgb_image).toImageMsg();
    rgb_pub_.publish(*msg, rgb_info_);

    // cv::imshow("RGB", _rgb_image);
    // cv::waitKey(1);
    _rgb_flag = false;
  }
}

void KinectRosComponent::restart_streams()
{
  if (fn_dev_ == nullptr) {
    return;
  }

  RCLCPP_WARN(
    get_logger(),
    "KinectRos.-> Restarting Kinect depth/video streams after missing depth frames.");

  // Recuperacion suave: no reabre el dispositivo USB completo, solo reinicia
  // los streams. Esto suele destrabar libfreenect cuando el Kinect deja de
  // mandar frames por un pico del bus USB o por arranque inestable.
  freenect_stop_depth(fn_dev_);
  freenect_stop_video(fn_dev_);

  _depth_flag = false;
  _rgb_flag = false;
  _freenect_depth_pointer = nullptr;
  _freenect_rgb_pointer = nullptr;

  int ret = freenect_start_depth(fn_dev_);
  if (ret < 0) {
    RCLCPP_ERROR(get_logger(), "KinectRos.-> Failed to restart depth stream: %d", ret);
  }

  ret = freenect_start_video(fn_dev_);
  if (ret < 0) {
    RCLCPP_ERROR(get_logger(), "KinectRos.-> Failed to restart RGB stream: %d", ret);
  }
}
}

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(kinect_ros2::KinectRosComponent)

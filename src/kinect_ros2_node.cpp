#include "rclcpp/rclcpp.hpp"
#include "kinect_ros2/kinect_ros2_component.hpp"
#include "class_loader/class_loader.hpp"
#include "ament_index_cpp/get_package_prefix.hpp"
#include "rclcpp_components/node_factory.hpp"

std::vector<class_loader::ClassLoader *> _loaders;
std::vector<rclcpp_components::NodeInstanceWrapper> _node_wrappers;

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_depth_image_proc_component()
{
  auto path_prefix = ament_index_cpp::get_package_prefix("depth_image_proc");
  auto loader = new class_loader::ClassLoader(path_prefix + "/lib/libdepth_image_proc.so");
  auto classes = loader->getAvailableClasses<rclcpp_components::NodeFactory>();

  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);
  // Remaps con la sintaxis actual de ROS 2. El componente PointCloudXyzNode
  // espera image_rect/camera_info y publica "points" en el mismo namespace
  // del ejecutable (/hardware/camera/points cuando se lanza desde hardware).
  std::vector<std::string> arguments {
    "--ros-args",
    "--remap", "image_rect:=depth/image_raw",
    "--remap", "camera_info:=depth/camera_info",
    "--remap", "__node:=point_cloud_xyz"
  };
  options.arguments(arguments);

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node;
  for (auto clazz : classes) {
    auto node_factory = loader->createInstance<rclcpp_components::NodeFactory>(clazz);
    auto wrapper = node_factory->create_node_instance(options);
    if (clazz == "rclcpp_components::NodeFactoryTemplate<depth_image_proc::PointCloudXyzNode>") {
      node = wrapper.get_node_base_interface();
      _node_wrappers.push_back(wrapper);
      break;
    }
  }
  if (node != nullptr) {
    _loaders.push_back(loader);
    return node;
  }
  throw std::invalid_argument("depth_image_proc::PointCloudXyzNode not found");
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  // El driver freenect procesa eventos USB dentro de su timer. Usar varios
  // hilos evita que ese trabajo bloquee al componente que convierte profundidad
  // a nube de puntos, lo cual estabiliza /hardware/camera/points.
  rclcpp::executors::MultiThreadedExecutor exec;
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);

  auto kinect_component = std::make_shared<kinect_ros2::KinectRosComponent>(options);
  auto depth_image_proc_component = get_depth_image_proc_component();

  exec.add_node(kinect_component);
  exec.add_node(depth_image_proc_component);

  exec.spin();

  for (auto wrapper : _node_wrappers) {
    exec.remove_node(wrapper.get_node_base_interface());
  }
  _node_wrappers.clear();

  rclcpp::shutdown();

  return 0;
}

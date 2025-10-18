#ifndef ROS2_CONTROL_DEMO_EXAMPLE_7__R6BOT_HARDWARE_HPP_
#define ROS2_CONTROL_DEMO_EXAMPLE_7__R6BOT_HARDWARE_HPP_
#include "string"
#include "unordered_map"
#include "vector"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "ros2_control_demo_example_7/arduino_comms.hpp"
#include "ros2_control_demo_example_7/joint.hpp"

using hardware_interface::return_type;

namespace ros2_control_demo_example_7
{
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class RobotSystem : public hardware_interface::SystemInterface
{
struct Config
{
  float loop_rate=30.0;
  std::string device="/dev/tty/ACM0";
  int baud_rate=115200;
  int timeout_ms=10000;
  // Default value, will be overridden by individual joint values when available
  int default_enc_counts_per_rev=677;
};

public:
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  return_type write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override;

private:
  ArduinoComms comms_;
  Config cfg_;
  std::vector<Joint> joints_;
  
  std::vector<double> joint_position_command_;
  std::vector<double> joint_velocities_command_;
  std::vector<double> joint_position_;
  std::vector<double> joint_velocities_;
  
  // Map to store encoder counts per revolution for each joint
  std::unordered_map<std::string, int> joint_enc_counts_;
  
  std::unordered_map<std::string, std::vector<std::string>> joint_interfaces = {
    {"position", {}}, {"velocity", {}}};
};

}  // namespace ros2_control_demo_example_7
#endif  // ROS2_CONTROL_DEMO_EXAMPLE_7__R6BOT_HARDWARE_HPP_

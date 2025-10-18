#include "ros2_control_demo_example_7/r6bot_hardware.hpp"
#include <string>
#include "rclcpp/logging.hpp"
#include <vector>
#include "rclcpp/rclcpp.hpp"

namespace ros2_control_demo_example_7
{
CallbackReturn RobotSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }
  
  // Read general configuration parameters
  cfg_.loop_rate = std::stof(info_.hardware_parameters["loop_rate"]);
  cfg_.device = info_.hardware_parameters["device"];
  cfg_.baud_rate = std::stoi(info_.hardware_parameters["baud_rate"]);
  cfg_.timeout_ms = std::stoi(info_.hardware_parameters["timeout_ms"]);
  
  // Read default encoder counts per revolution (fallback value if joint-specific value is not provided)
  if (info_.hardware_parameters.count("enc_counts_per_rev") > 0) {
    cfg_.default_enc_counts_per_rev = std::stoi(info_.hardware_parameters["enc_counts_per_rev"]);
  }
  
  // Initialize joint state and command storage
  joint_position_.resize(info_.joints.size(), 0);
  joint_velocities_.resize(info_.joints.size(), 0);
  joint_position_command_.resize(info_.joints.size(), 0);
  
  // Initialize the joints
  joints_.resize(info_.joints.size());
  
  // Loop through all joints to initialize them
  for (size_t i = 0; i < info_.joints.size(); i++)
  {
    const auto & joint = info_.joints[i];
    const std::string & joint_name = joint.name;
    
    // Try to find joint-specific encoder counts parameter in the format "joint_X_enc_counts_per_rev"
    std::string enc_param_name = joint_name + "_enc_counts_per_rev";
    int enc_counts = cfg_.default_enc_counts_per_rev;  // Default value
    
    // Check if there's a specific parameter for this joint
    for (const auto & [key, value] : info_.hardware_parameters)
    {
      if (key == enc_param_name)
      {
        enc_counts = std::stoi(value);
        RCLCPP_INFO(
          rclcpp::get_logger("RobotSystem"),
          "Using custom encoder counts for %s: %d", joint_name.c_str(), enc_counts);
        break;
      }
    }
    
    // Store the encoder counts in our map
    joint_enc_counts_[joint_name] = enc_counts;
    
    // Initialize the joint with its specific encoder counts
    joints_[i].setup(joint_name, enc_counts);
  }
  
  // Map the interfaces
  for (const auto & joint : info_.joints)
  {
    for (const auto & interface : joint.state_interfaces)
    {
      joint_interfaces[interface.name].push_back(joint.name);
    }
  }

  // Attempt to connect to the hardware
  try 
  {
    comms_.connect(cfg_.device, cfg_.baud_rate, cfg_.timeout_ms);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(
      rclcpp::get_logger("RobotSystem"),
      "Failed to connect to hardware: %s", e.what());
    return CallbackReturn::ERROR;
  }
  
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RobotSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  int ind = 0;
  for (const auto & joint_name : joint_interfaces["position"])
  {
    state_interfaces.emplace_back(joint_name, "position", &joint_position_[ind++]);
  }

  ind = 0;
  for (const auto & joint_name : joint_interfaces["velocity"])
  {
    state_interfaces.emplace_back(joint_name, "velocity", &joint_velocities_[ind++]);
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> RobotSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  int ind = 0;
  for (const auto & joint_name : joint_interfaces["position"])
  {
    command_interfaces.emplace_back(joint_name, "position", &joint_position_command_[ind++]);
  }

  return command_interfaces;
}

return_type RobotSystem::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!comms_.is_connected())
  {
    return return_type::ERROR;
  }

  // Declare a vector to hold the encoder values for all joints
  std::vector<int> joint_encoders(joints_.size());

  // Read encoder values from hardware for all joints
  comms_.read_encoder_values(joint_encoders);

  // Calculate position and velocity for each joint
  double delta_seconds = period.seconds();
  
  // Iterate through all joints to update their positions and velocities
  for (size_t i = 0; i < joints_.size(); i++)
  {
    // Store previous position for velocity calculation
    double pos_prev = joint_position_[i];
    
    // Update joint position based on encoder values
    joints_[i].update_from_encoder(joint_encoders[i]);
    joint_position_[i] = joints_[i].position;
    
    // Calculate velocity based on position change
    if (delta_seconds > 0.0001)  // Avoid division by very small numbers
    {
      joint_velocities_[i] = (joint_position_[i] - pos_prev) / delta_seconds;
    }
    else
    {
      joint_velocities_[i] = 0.0;
    }
  }

  return return_type::OK;
}

return_type RobotSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  // Check if communication is connected
  if (!comms_.is_connected())
  {
    return return_type::ERROR;
  }

  // Use a vector to store motor counts for each joint
  std::vector<int> motor_counts_per_loop(joints_.size(), 0);

  // Loop through the joints and calculate motor counts based on the commanded positions
	for (size_t i = 0; i < joints_.size(); i++) {
	    motor_counts_per_loop[i] = static_cast<int>(
		joint_position_command_[i] / joints_[i].rads_per_count / cfg_.loop_rate);

	    std::cout << "Joint[" << i << "] " << joints_[i].name 
		      << " | Cmd(rad): " << joint_position_command_[i]
		      << " | rads_per_count: " << joints_[i].rads_per_count
		      << " | MotorCount: " << motor_counts_per_loop[i] << "\n";
	}

  
  // Send the calculated motor counts to the hardware
  comms_.set_motor_values(motor_counts_per_loop);
  
  return return_type::OK;
}

}  // namespace ros2_control_demo_example_7

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  ros2_control_demo_example_7::RobotSystem, hardware_interface::SystemInterface)

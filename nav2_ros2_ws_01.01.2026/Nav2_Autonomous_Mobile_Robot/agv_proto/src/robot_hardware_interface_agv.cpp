#include "agv_proto/robot_hardware_interface_agv.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <vector>

#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include <std_msgs/msg/float32.hpp>  // Float64 message type
#include <angles/angles.h>

namespace agv_proto_hardware
{
  hardware_interface::CallbackReturn DiffBotSystemHardware::on_init(
    const hardware_interface::HardwareInfo & info)
  {
    if (
      hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }

    hw_start_sec_ = hardware_interface::stod(info_.hardware_parameters["example_param_hw_start_duration_sec"]);
    hw_stop_sec_ = hardware_interface::stod(info_.hardware_parameters["example_param_hw_stop_duration_sec"]);

    hw_positions_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
    hw_velocities_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
    hw_commands_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());

    for (const hardware_interface::ComponentInfo & joint : info_.joints)
    {
      if (joint.command_interfaces.size() != 1)
      {
        RCLCPP_FATAL(
          rclcpp::get_logger("DiffBotSystemHardware"),
                     "Joint '%s' has %zu command interfaces found. 1 expected.", joint.name.c_str(),
                     joint.command_interfaces.size());
        return hardware_interface::CallbackReturn::ERROR;
      }

      if (joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
      {
        RCLCPP_FATAL(
          rclcpp::get_logger("DiffBotSystemHardware"),
                     "Joint '%s' have %s command interfaces found. '%s' expected.", joint.name.c_str(),
                     joint.command_interfaces[0].name.c_str(), hardware_interface::HW_IF_VELOCITY);
        return hardware_interface::CallbackReturn::ERROR;
      }

      if (joint.state_interfaces.size() != 2)
      {
        RCLCPP_FATAL(
          rclcpp::get_logger("DiffBotSystemHardware"),
                     "Joint '%s' has %zu state interface. 2 expected.", joint.name.c_str(),
                     joint.state_interfaces.size());
        return hardware_interface::CallbackReturn::ERROR;
      }

      if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION)
      {
        RCLCPP_FATAL(
          rclcpp::get_logger("DiffBotSystemHardware"),
                     "Joint '%s' have '%s' as first state interface. '%s' expected.", joint.name.c_str(),
                     joint.state_interfaces[0].name.c_str(), hardware_interface::HW_IF_POSITION);
        return hardware_interface::CallbackReturn::ERROR;
      }

      if (joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY)
      {
        RCLCPP_FATAL(
          rclcpp::get_logger("DiffBotSystemHardware"),
                     "Joint '%s' have '%s' as second state interface. '%s' expected.", joint.name.c_str(),
                     joint.state_interfaces[1].name.c_str(), hardware_interface::HW_IF_VELOCITY);
        return hardware_interface::CallbackReturn::ERROR;
      }
    }

    // Initialize ROS 2 publisher and subscriber
    node_ = rclcpp::Node::make_shared("diffbot_hardware_node");

    speed_ = node_->create_publisher<std_msgs::msg::Float32MultiArray>("speed", 20);
//    left_speed_ = node_->create_publisher<std_msgs::msg::Float32>("left_speed", 10);
//    right_speed_ = node_->create_publisher<std_msgs::msg::Float32>("right_speed", 10);

    left_encoder_ = node_->create_subscription<std_msgs::msg::Float32>(
      "left_encoder", 20, [this](const std_msgs::msg::Float32::SharedPtr msg) {
        latest_left_encoder_value_ = msg->data;
      });

    right_encoder_ = node_->create_subscription<std_msgs::msg::Float32>(
      "right_encoder", 20, [this](const std_msgs::msg::Float32::SharedPtr msg) {
        latest_right_encoder_value_ = msg->data;
      });

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> DiffBotSystemHardware::export_state_interfaces()
  {
    std::vector<hardware_interface::StateInterface> state_interfaces;
    for (auto i = 0u; i < info_.joints.size(); i++)
    {
      state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]));
      state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]));
    }

    return state_interfaces;
  }

  std::vector<hardware_interface::CommandInterface> DiffBotSystemHardware::export_command_interfaces()
  {
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    for (auto i = 0u; i < info_.joints.size(); i++)
    {
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_[i]));
    }

    return command_interfaces;
  }

  hardware_interface::CallbackReturn DiffBotSystemHardware::on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/)
  {
    for (auto i = 0; i < hw_start_sec_; i++)
    {
      RCLCPP_INFO(
        rclcpp::get_logger("DiffBotSystemHardware"), "Starting... %.1f%%", (i + 1.0) / hw_start_sec_ * 100.0);
    }

    RCLCPP_INFO(rclcpp::get_logger("DiffBotSystemHardware"), "System successfully started!");

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn DiffBotSystemHardware::on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/)
  {
    for (auto i = 0; i < hw_stop_sec_; i++)
    {
      RCLCPP_INFO(
        rclcpp::get_logger("DiffBotSystemHardware"), "Stopping... %.1f%%", (i + 1.0) / hw_stop_sec_ * 100.0);
    }

    RCLCPP_INFO(rclcpp::get_logger("DiffBotSystemHardware"), "System successfully stopped!");

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::return_type DiffBotSystemHardware::read(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
  {

    if (rclcpp::ok())
    {
      rclcpp::spin_some(node_);
    }

    ////for (auto i = 0u; i < hw_positions_.size(); i++)
   /// {
   ////   hw_positions_[i] = latest_left_encoder_value_;
    //// hw_velocities_[i] = hw_commands_[i];
   /// }


    left_total+=angles::from_degrees((double)(1*latest_left_encoder_value_));
    right_total+=angles::from_degrees((double)(1*latest_right_encoder_value_));


    hw_positions_[1] = left_total;
    hw_positions_[0] = right_total;

/*
    RCLCPP_INFO(
      rclcpp::get_logger("DiffBotSystemHardware"), "Left Total Value: %f", left_total);
    RCLCPP_INFO(
      rclcpp::get_logger("DiffBotSystemHardware"), "Right Total value: %f", right_total);
*/
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type DiffBotSystemHardware::write(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
  {
    ////for (auto i = 0u; i < hw_commands_.size(); i++)
   //// {
     //// auto command = hw_commands_[i];
     auto msg = std::make_shared<std_msgs::msg::Float32MultiArray>();
     double left = (double)angles::to_degrees(hw_commands_[1]);
     double right = (double)angles::to_degrees(hw_commands_[0]);


    // Populate the message with left and right speeds
    msg->data.push_back(right);
    msg->data.push_back(left);
    
   
    

    // Ensure that the speeds are within the range of -1000 to 1000 before publishing
    if (left >= -1000 && left <= 1000 && right >= -1000 && right <= 1000) {
      speed_->publish(*msg);
    }

    return hardware_interface::return_type::OK;
  }

}  // namespace agv_proto_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  agv_proto_hardware::DiffBotSystemHardware, hardware_interface::SystemInterface)


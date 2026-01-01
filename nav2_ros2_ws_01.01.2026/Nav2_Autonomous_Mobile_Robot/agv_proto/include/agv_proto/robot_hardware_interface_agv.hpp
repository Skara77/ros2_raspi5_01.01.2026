#ifndef ROS2_CONTROL_DEMO_EXAMPLE_2__DIFFBOT_SYSTEM_HPP_
#define ROS2_CONTROL_DEMO_EXAMPLE_2__DIFFBOT_SYSTEM_HPP_

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include <std_msgs/msg/float32.hpp>  // Float64 message type
#include <std_msgs/msg/float32_multi_array.hpp>  // Updated message type

namespace agv_proto_hardware
{
  class DiffBotSystemHardware : public hardware_interface::SystemInterface
  {
  public:
    RCLCPP_SHARED_PTR_DEFINITIONS(DiffBotSystemHardware)

    hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareInfo & info) override;

      std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

      std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

      hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State & previous_state) override;

        hardware_interface::CallbackReturn on_deactivate(
          const rclcpp_lifecycle::State & previous_state) override;

          hardware_interface::return_type read(
            const rclcpp::Time & time, const rclcpp::Duration & period) override;

            hardware_interface::return_type write(
              const rclcpp::Time & time, const rclcpp::Duration & period) override;

  private:
    // Parameters for the DiffBot simulation
    double hw_start_sec_;
    double hw_stop_sec_;

    // Store the command for the simulated robot
    std::vector<double> hw_commands_;
    std::vector<double> hw_positions_;
    std::vector<double> hw_velocities_;

    // Publisher and Subscriber for ROS 2 topics
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr speed_;
    //rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr left_speed_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr left_encoder_;
    //rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr right_speed_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr right_encoder_;

    // Node shared pointer
    rclcpp::Node::SharedPtr node_;

    // Latest encoder value from the left encoder
    double latest_left_encoder_value_=0;
    double latest_right_encoder_value_=0;
    double left_total=0;
    double right_total=0;


  };

}  // namespace agv_proto_hardware

#endif  // ROS2_CONTROL_DEMO_EXAMPLE_2__DIFFBOT_SYSTEM_HPP_

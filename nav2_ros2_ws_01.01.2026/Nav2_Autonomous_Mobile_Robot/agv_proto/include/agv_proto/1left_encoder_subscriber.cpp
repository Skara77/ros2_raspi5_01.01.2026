#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>  // Change to Float64

class LeftEncoderSubscriber : public rclcpp::Node
{
public:
    LeftEncoderSubscriber()
    : Node("left_encoder_subscriber")
    {
        // Create a subscription to the "left_encoder" topic.
        subscription_ = this->create_subscription<std_msgs::msg::Float64>(  // Change to Float64
        "left_encoder", 10, std::bind(&LeftEncoderSubscriber::topic_callback, this, std::placeholders::_1));
    }

private:
    // Callback function that will be called whenever a new message is received on the "left_encoder" topic.
    void topic_callback(const std_msgs::msg::Float64::SharedPtr msg)  // Change to Float64
    {
        double left_encoder_value = msg->data;  // Change to double

        // Log the received left_encoder value as an info message.
        RCLCPP_INFO(this->get_logger(), "Received left_encoder value: '%f'", left_encoder_value);
    }

    // ROS2 subscription object.
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr subscription_;  // Change to Float64
};

int main(int argc, char *argv[])
{
    // Initialize the ROS2 system.
    rclcpp::init(argc, argv);

    // Create an instance of the LeftEncoderSubscriber node.
    auto node = std::make_shared<LeftEncoderSubscriber>();

    // Spin the node so it can process callbacks.
    rclcpp::spin(node);

    // Shutdown the ROS2 system.
    rclcpp::shutdown();
    return 0;
}


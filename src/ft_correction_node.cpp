#include "ft_correction/ft_correction_node.hpp"

#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using std::placeholders::_1;

FtCorrectionNode::FtCorrectionNode()
: Node("ft_correction")
{
  const auto input_topic = this->declare_parameter<std::string>("input_topic", "/force_torque_sensor_broadcaster/wrench_filtered");
  const auto output_topic = this->declare_parameter<std::string>("output_topic", "/ft_correction/wrench_corrected");
  target_frame_ = this->declare_parameter<std::string>("target_frame", "gripper_tcp");

  publisher_ = this->create_publisher<geometry_msgs::msg::WrenchStamped>(output_topic, 10);
  subscription_ = this->create_subscription<geometry_msgs::msg::WrenchStamped>(input_topic, 10, std::bind(&FtCorrectionNode::wrench_callback, this, _1));

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

std::optional<geometry_msgs::msg::WrenchStamped> FtCorrectionNode::shift_to_target_frame(
  const geometry_msgs::msg::WrenchStamped & msg, const std::string & target_frame)
{
  geometry_msgs::msg::WrenchStamped shifted;
  try {
    const auto transform = tf_buffer_->lookupTransform(target_frame, msg.header.frame_id, tf2::TimePointZero);
    tf2::doTransform(msg, shifted, transform);
    shifted.header.stamp = msg.header.stamp;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,"Could not shift wrench from '%s' to '%s': %s",msg.header.frame_id.c_str(), target_frame.c_str(), ex.what());
    return std::nullopt;
  }
  return shifted;
}

void FtCorrectionNode::wrench_callback(const geometry_msgs::msg::WrenchStamped & msg)
{
  const auto shifted = shift_to_target_frame(msg, target_frame_);
  if (!shifted.has_value()) return;
  
  publisher_->publish(*shifted);
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FtCorrectionNode>());
  rclcpp::shutdown();
  return 0;
}

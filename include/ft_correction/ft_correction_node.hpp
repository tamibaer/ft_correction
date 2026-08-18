#ifndef FT_CORRECTION__FT_CORRECTION_NODE_HPP_
#define FT_CORRECTION__FT_CORRECTION_NODE_HPP_

#include <memory>
#include <optional>
#include <string>

#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class FtCorrectionNode : public rclcpp::Node
{
public:
  FtCorrectionNode();

private:
  void wrench_callback(const geometry_msgs::msg::WrenchStamped & msg);

  std::optional<geometry_msgs::msg::WrenchStamped> shift_to_target_frame(const geometry_msgs::msg::WrenchStamped & msg, const std::string & target_frame);

  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr subscription_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr publisher_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::string target_frame_;
};

#endif  

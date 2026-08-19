#ifndef FT_CORRECTION__FT_CORRECTION_NODE_HPP_
#define FT_CORRECTION__FT_CORRECTION_NODE_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/accel_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "kdl/chain.hpp"
#include "kdl/chainfksolverpos_recursive.hpp"
#include "kdl/chainjnttojacdotsolver.hpp"
#include "kdl/chainjnttojacsolver.hpp"
#include "kdl/jntarray.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2/LinearMath/Vector3.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class FtCorrectionNode : public rclcpp::Node
{
public:
  FtCorrectionNode();

private:
  struct Wrench
  {
    tf2::Vector3 force{0, 0, 0};
    tf2::Vector3 torque{0, 0, 0};
  };

  struct RigidBodyMotion
  {
    tf2::Matrix3x3 rotation_body_from_world{1, 0, 0, 0, 1, 0, 0, 0, 1};
    tf2::Vector3 velocity{0, 0, 0};    // linear velocity of motion_frame_ origin, motion_frame_ [m/s]
    tf2::Vector3 omega{0, 0, 0};       // angular velocity, motion_frame_ [rad/s]
    tf2::Vector3 alpha{0, 0, 0};       // angular acceleration, motion_frame_ [rad/s^2]
    tf2::Vector3 accel{0, 0, 0};       // linear accel of motion_frame_ origin, motion_frame_ [m/s^2]
    bool accel_valid{false};           // false until qddot has been differentiated at least once
  };

  void wrench_callback(const geometry_msgs::msg::WrenchStamped & msg);

  std::optional<geometry_msgs::msg::WrenchStamped> transform_wrench(
    const geometry_msgs::msg::WrenchStamped & msg, const std::string & target_frame);

  // Builds the KDL chain reference_frame_ -> motion_frame_ from /robot_description
  // (once; ignored if already built). Needed before joint_state_callback can
  // compute anything.
  void robot_description_callback(const std_msgs::msg::String & msg);

  // Drives the joint-space kinematics: matches joint names against the KDL
  // chain, low-pass filters qdot, differentiates qdot (already filtered) into
  // qddot, then calls update_motion_from_joint_state().
  void joint_state_callback(const sensor_msgs::msg::JointState & msg);

  // v = J*qdot, a = Jdot*qdot + J*qddot (KDL hybrid representation: base-frame
  // axes, reference point at the chain tip), rotated into motion_frame_ (body)
  // axes via the same forward kinematics. Updates latest_motion_.
  void update_motion_from_joint_state();

  // F = m*g_body, T = r_cg x F, with g_body expressed in motion_frame_.
  Wrench compute_gravity_wrench(const tf2::Matrix3x3 & rotation_body_from_world) const;

  // Newton-Euler rigid-body inertial reaction wrench of the tool, referred to
  // the sensor origin, expressed in motion_frame_ (body frame).
  Wrench compute_inertial_wrench(const RigidBodyMotion & motion) const;

  void publish_debug_wrenches(
    const geometry_msgs::msg::WrenchStamped & source, const RigidBodyMotion & motion,
    const Wrench & gravity, const Wrench & inertial) const;

  // Single-pole IIR low-pass, alpha = dt / (tau + dt) with tau = 1/(2*pi*fc).
  static double low_pass(double input, double previous, double dt, double cutoff_hz);
  static tf2::Vector3 low_pass(
    const tf2::Vector3 & input, const tf2::Vector3 & previous, double dt, double cutoff_hz);

  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr subscription_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr publisher_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // --- debug: expose the intermediate terms so gravity/inertial/kinematics
  // can be inspected directly instead of only their combined effect on the
  // corrected wrench ---
  bool publish_debug_topics_{true};
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr gravity_wrench_pub_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr inertial_wrench_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr motion_twist_pub_;
  rclcpp::Publisher<geometry_msgs::msg::AccelStamped>::SharedPtr motion_accel_pub_;

  std::string target_frame_;    // frame the corrected wrench is published in (e.g. gripper_tcp)
  std::string motion_frame_;    // frame the physics (bias/gravity/inertial + kinematics) is computed in (e.g. ur5e_tool0, the actual F/T sensor) -- also the KDL chain's tip link
  std::string reference_frame_; // fixed, Z-up world frame gravity is expressed in -- also the KDL chain's base link

  // --- bias ---
  tf2::Vector3 bias_force_{0, 0, 0};
  tf2::Vector3 bias_torque_{0, 0, 0};

  // --- gravity compensation ---
  // Default OFF: the UR controller already uses the payload mass/CoG entered
  // on the teach pendant to remove the tool's weight from its TCP force
  // estimate, so /wrench_filtered is typically already gravity-clean at
  // rest. Enabling this on top double-subtracts the tool weight -- observed
  // empirically as a resting offset of ~tool_mass*gravity after "correction".
  bool enable_gravity_compensation_{false};
  double gravity_{9.81};

  // --- tool rigid-body parameters, expressed in motion_frame_ axes ---
  double tool_mass_{0.0};
  tf2::Vector3 tool_com_{0, 0, 0};        // sensor origin -> tool CoG
  tf2::Matrix3x3 tool_inertia_{           // about the CoG
    0, 0, 0,
    0, 0, 0,
    0, 0, 0};

  // --- inertial compensation ---
  bool enable_inertial_compensation_{true};
  double velocity_filter_cutoff_hz_{5.0};  // filters qdot before it is differentiated into qddot
  double accel_filter_cutoff_hz_{3.0};     // additional light smoothing on qddot itself

  // sign applied to (gravity - inertial) when adding it onto the debiased
  // measurement; -1.0 (default) implements the physically expected
  // W_external = W_measured - W_gravity + W_inertial (see wrench_callback
  // for the derivation of why gravity and inertial have opposite relative
  // sign here). Flip to +1.0 if empirical tests show the sensor reports the
  // opposite convention for this setup.
  double compensation_sign_{-1.0};

  // --- joint-space kinematics (preferred over TF differencing: UR already
  // publishes q/qdot, so only qdot needs to be differentiated once for
  // qddot, instead of differentiating a TF pose twice) ---
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_sub_;

  bool chain_ready_{false};
  KDL::Chain kdl_chain_;
  unsigned int n_joints_{0};
  std::vector<std::string> joint_names_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;
  std::unique_ptr<KDL::ChainJntToJacDotSolver> jac_dot_solver_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;

  bool have_joint_state_{false};
  bool have_qddot_{false};
  rclcpp::Time prev_joint_state_stamp_;
  KDL::JntArray q_;
  std::vector<double> qdot_smooth_;
  std::vector<double> qdot_smooth_prev_;
  std::vector<double> qddot_filtered_;

  RigidBodyMotion latest_motion_;
  bool latest_motion_valid_{false};
};

#endif  // FT_CORRECTION__FT_CORRECTION_NODE_HPP_

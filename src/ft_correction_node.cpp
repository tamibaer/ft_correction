#include "ft_correction/ft_correction_node.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

#include "kdl/frames.hpp"
#include "kdl/jntarrayvel.hpp"
#include "kdl_parser/kdl_parser.hpp"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using std::placeholders::_1;

namespace
{
constexpr double kPi = 3.14159265358979323846;

tf2::Vector3 to_vector3(const std::vector<double> & v, const char * name)
{
  if (v.size() != 3) {
    throw std::invalid_argument(std::string("parameter '") + name + "' must have exactly 3 elements");
  }
  return tf2::Vector3(v[0], v[1], v[2]);
}

// [Ixx, Iyy, Izz, Ixy, Ixz, Iyz]
tf2::Matrix3x3 to_inertia_matrix(const std::vector<double> & v)
{
  if (v.size() != 6) {
    throw std::invalid_argument("parameter 'tool_inertia' must have exactly 6 elements [Ixx,Iyy,Izz,Ixy,Ixz,Iyz]");
  }
  return tf2::Matrix3x3(
    v[0], v[3], v[4],
    v[3], v[1], v[5],
    v[4], v[5], v[2]);
}

}  // namespace

FtCorrectionNode::FtCorrectionNode()
: Node("ft_correction")
{
  const auto input_topic = this->declare_parameter<std::string>("input_topic", "/force_torque_sensor_broadcaster/wrench_filtered");
  const auto output_topic = this->declare_parameter<std::string>("output_topic", "/ft_correction/wrench_corrected");
  const auto joint_states_topic = this->declare_parameter<std::string>("joint_states_topic", "/joint_states");
  const auto robot_description_topic = this->declare_parameter<std::string>("robot_description_topic", "/robot_description");
  target_frame_ = this->declare_parameter<std::string>("target_frame", "gripper_tcp");
  motion_frame_ = this->declare_parameter<std::string>("motion_frame", "ur5e_tool0");
  reference_frame_ = this->declare_parameter<std::string>("reference_frame", "world");

  const auto bias_force = this->declare_parameter<std::vector<double>>("bias_force", {0.0, 0.0, 0.0});
  const auto bias_torque = this->declare_parameter<std::vector<double>>("bias_torque", {0.0, 0.0, 0.0});
  bias_force_ = to_vector3(bias_force, "bias_force");
  bias_torque_ = to_vector3(bias_torque, "bias_torque");

  enable_gravity_compensation_ = this->declare_parameter<bool>("enable_gravity_compensation", false);
  gravity_ = this->declare_parameter<double>("gravity", 9.81);

  tool_mass_ = this->declare_parameter<double>("tool_mass", 0.0);
  const auto tool_com = this->declare_parameter<std::vector<double>>("tool_com", {0.0, 0.0, 0.0});
  tool_com_ = to_vector3(tool_com, "tool_com");
  const auto tool_inertia = this->declare_parameter<std::vector<double>>(
    "tool_inertia", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  tool_inertia_ = to_inertia_matrix(tool_inertia);

  enable_inertial_compensation_ = this->declare_parameter<bool>("enable_inertial_compensation", true);
  velocity_filter_cutoff_hz_ = this->declare_parameter<double>("velocity_filter_cutoff_hz", 5.0);
  accel_filter_cutoff_hz_ = this->declare_parameter<double>("accel_filter_cutoff_hz", 3.0);
  compensation_sign_ = this->declare_parameter<double>("compensation_sign", -1.0);
  publish_debug_topics_ = this->declare_parameter<bool>("publish_debug_topics", true);

  publisher_ = this->create_publisher<geometry_msgs::msg::WrenchStamped>(output_topic, 10);
  subscription_ = this->create_subscription<geometry_msgs::msg::WrenchStamped>(input_topic, 10, std::bind(&FtCorrectionNode::wrench_callback, this, _1));

  joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    joint_states_topic, rclcpp::SensorDataQoS(),
    std::bind(&FtCorrectionNode::joint_state_callback, this, _1));

  // robot_state_publisher latches /robot_description (transient_local), so
  // this still works even if ft_correction starts after it.
  rclcpp::QoS robot_description_qos(1);
  robot_description_qos.transient_local();
  robot_description_sub_ = this->create_subscription<std_msgs::msg::String>(
    robot_description_topic, robot_description_qos,
    std::bind(&FtCorrectionNode::robot_description_callback, this, _1));

  if (publish_debug_topics_) {
    gravity_wrench_pub_ = this->create_publisher<geometry_msgs::msg::WrenchStamped>("~/debug/gravity_wrench", 10);
    inertial_wrench_pub_ = this->create_publisher<geometry_msgs::msg::WrenchStamped>("~/debug/inertial_wrench", 10);
    motion_twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("~/debug/motion_twist", 10);
    motion_accel_pub_ = this->create_publisher<geometry_msgs::msg::AccelStamped>("~/debug/motion_accel", 10);
  }

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

std::optional<geometry_msgs::msg::WrenchStamped> FtCorrectionNode::transform_wrench(
  const geometry_msgs::msg::WrenchStamped & msg, const std::string & target_frame)
{
  geometry_msgs::msg::WrenchStamped shifted;
  try {
    const auto transform = tf_buffer_->lookupTransform(target_frame, msg.header.frame_id, msg.header.stamp);
    tf2::doTransform(msg, shifted, transform);
    shifted.header.stamp = msg.header.stamp;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Could not transform wrench from '%s' to '%s': %s",
      msg.header.frame_id.c_str(), target_frame.c_str(), ex.what());
    return std::nullopt;
  }
  return shifted;
}

double FtCorrectionNode::low_pass(double input, double previous, double dt, double cutoff_hz)
{
  if (cutoff_hz <= 0.0 || dt <= 0.0) {
    return input;
  }
  const double tau = 1.0 / (2.0 * kPi * cutoff_hz);
  const double alpha = dt / (tau + dt);
  return previous + (input - previous) * alpha;
}

tf2::Vector3 FtCorrectionNode::low_pass(
  const tf2::Vector3 & input, const tf2::Vector3 & previous, double dt, double cutoff_hz)
{
  return tf2::Vector3(
    low_pass(input.x(), previous.x(), dt, cutoff_hz),
    low_pass(input.y(), previous.y(), dt, cutoff_hz),
    low_pass(input.z(), previous.z(), dt, cutoff_hz));
}

FtCorrectionNode::Wrench FtCorrectionNode::compute_gravity_wrench(
  const tf2::Matrix3x3 & rotation_body_from_world) const
{
  const tf2::Vector3 gravity_world(0.0, 0.0, -gravity_);
  const tf2::Vector3 gravity_body = rotation_body_from_world * gravity_world;
  const tf2::Vector3 force = tool_mass_ * gravity_body;
  return {force, tool_com_.cross(force)};
}

FtCorrectionNode::Wrench FtCorrectionNode::compute_inertial_wrench(
  const RigidBodyMotion & motion) const
{
  if (!motion.accel_valid) {
    return {};
  }

  const tf2::Vector3 & omega = motion.omega;
  const tf2::Vector3 & alpha = motion.alpha;
  const tf2::Vector3 & a_s = motion.accel;

  // acceleration of the tool CoG, referred to the sensor origin
  const tf2::Vector3 a_cg = a_s + alpha.cross(tool_com_) + omega.cross(omega.cross(tool_com_));
  const tf2::Vector3 force = tool_mass_ * a_cg;

  const tf2::Vector3 I_omega = tool_inertia_ * omega;
  const tf2::Vector3 I_alpha = tool_inertia_ * alpha;
  return {force, I_alpha + omega.cross(I_omega) + tool_com_.cross(force)};
}

void FtCorrectionNode::robot_description_callback(const std_msgs::msg::String & msg)
{
  if (chain_ready_) {
    return;
  }

  KDL::Tree tree;
  if (!kdl_parser::treeFromString(msg.data, tree)) {
    RCLCPP_ERROR(this->get_logger(), "Failed to parse '%s' into a KDL tree", "/robot_description");
    return;
  }
  if (!tree.getChain(reference_frame_, motion_frame_, kdl_chain_)) {
    RCLCPP_ERROR(
      this->get_logger(), "No kinematic chain from '%s' to '%s' in the URDF -- check reference_frame/motion_frame",
      reference_frame_.c_str(), motion_frame_.c_str());
    return;
  }

  n_joints_ = kdl_chain_.getNrOfJoints();
  for (const auto & segment : kdl_chain_.segments) {
    if (segment.getJoint().getType() != KDL::Joint::None) {
      joint_names_.push_back(segment.getJoint().getName());
    }
  }

  jac_solver_ = std::make_unique<KDL::ChainJntToJacSolver>(kdl_chain_);
  jac_dot_solver_ = std::make_unique<KDL::ChainJntToJacDotSolver>(kdl_chain_);
  fk_solver_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(kdl_chain_);

  q_.resize(n_joints_);
  qdot_smooth_.assign(n_joints_, 0.0);
  qdot_smooth_prev_.assign(n_joints_, 0.0);
  qddot_filtered_.assign(n_joints_, 0.0);

  chain_ready_ = true;
  RCLCPP_INFO(
    this->get_logger(),
    "KDL chain '%s' -> '%s' ready (%u joints); driving gravity/inertial compensation from /joint_states",
    reference_frame_.c_str(), motion_frame_.c_str(), n_joints_);
}

void FtCorrectionNode::joint_state_callback(const sensor_msgs::msg::JointState & msg)
{
  if (!chain_ready_) {
    return;
  }

  std::vector<double> qdot_curr(n_joints_);
  for (unsigned int i = 0; i < n_joints_; ++i) {
    const auto it = std::find(msg.name.begin(), msg.name.end(), joint_names_[i]);
    if (it == msg.name.end()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Joint '%s' not found in /joint_states", joint_names_[i].c_str());
      return;
    }
    const std::size_t idx = std::distance(msg.name.begin(), it);
    q_(i) = msg.position[idx];
    qdot_curr[i] = msg.velocity[idx];
  }

  const rclcpp::Time stamp(msg.header.stamp);

  if (!have_joint_state_) {
    qdot_smooth_ = qdot_curr;
    qdot_smooth_prev_ = qdot_curr;
    prev_joint_state_stamp_ = stamp;
    have_joint_state_ = true;
    update_motion_from_joint_state();  // gravity term (orientation only) available immediately
    return;
  }

  const double dt = (stamp - prev_joint_state_stamp_).seconds();
  if (dt <= 1e-6) {
    return;  // duplicate or out-of-order sample
  }

  // Filter qdot BEFORE differentiating into qddot -- raw qdot differentiated
  // at the native /joint_states rate amplifies noise by ~1/dt before any
  // filter gets a chance to remove it. accel_filter_cutoff_hz_ then only does
  // light extra smoothing on the already-differentiated qddot.
  std::vector<double> qddot_raw(n_joints_);
  for (unsigned int i = 0; i < n_joints_; ++i) {
    qdot_smooth_[i] = low_pass(qdot_curr[i], qdot_smooth_[i], dt, velocity_filter_cutoff_hz_);
    qddot_raw[i] = (qdot_smooth_[i] - qdot_smooth_prev_[i]) / dt;
  }

  if (!have_qddot_) {
    qddot_filtered_ = qddot_raw;
  } else {
    for (unsigned int i = 0; i < n_joints_; ++i) {
      qddot_filtered_[i] = low_pass(qddot_raw[i], qddot_filtered_[i], dt, accel_filter_cutoff_hz_);
    }
  }
  have_qddot_ = true;

  qdot_smooth_prev_ = qdot_smooth_;
  prev_joint_state_stamp_ = stamp;

  update_motion_from_joint_state();
}

void FtCorrectionNode::update_motion_from_joint_state()
{
  KDL::Jacobian J(n_joints_);
  jac_solver_->JntToJac(q_, J);

  KDL::JntArray qdot_kdl(n_joints_);
  for (unsigned int i = 0; i < n_joints_; ++i) {
    qdot_kdl(i) = qdot_smooth_[i];
  }

  // v = J*qdot (KDL hybrid representation: base-frame axes, reference point
  // at the chain tip)
  KDL::Twist v_base = KDL::Twist::Zero();
  for (unsigned int i = 0; i < n_joints_; ++i) {
    v_base += J.getColumn(i) * qdot_smooth_[i];
  }

  // a = Jdot*qdot + J*qddot
  KDL::Twist jdot_qdot = KDL::Twist::Zero();
  jac_dot_solver_->JntToJacDot(KDL::JntArrayVel(q_, qdot_kdl), jdot_qdot);
  KDL::Twist j_qddot = KDL::Twist::Zero();
  for (unsigned int i = 0; i < n_joints_; ++i) {
    j_qddot += J.getColumn(i) * qddot_filtered_[i];
  }
  const KDL::Twist a_base = jdot_qdot + j_qddot;

  KDL::Frame ee_frame;
  fk_solver_->JntToCart(q_, ee_frame);

  const tf2::Matrix3x3 rotation_world_from_body(
    ee_frame.M(0, 0), ee_frame.M(0, 1), ee_frame.M(0, 2),
    ee_frame.M(1, 0), ee_frame.M(1, 1), ee_frame.M(1, 2),
    ee_frame.M(2, 0), ee_frame.M(2, 1), ee_frame.M(2, 2));
  const tf2::Matrix3x3 rotation_body_from_world = rotation_world_from_body.transpose();

  const tf2::Vector3 v_world(v_base.vel.x(), v_base.vel.y(), v_base.vel.z());
  const tf2::Vector3 omega_world(v_base.rot.x(), v_base.rot.y(), v_base.rot.z());
  const tf2::Vector3 a_world(a_base.vel.x(), a_base.vel.y(), a_base.vel.z());
  const tf2::Vector3 alpha_world(a_base.rot.x(), a_base.rot.y(), a_base.rot.z());

  RigidBodyMotion motion;
  motion.rotation_body_from_world = rotation_body_from_world;
  motion.velocity = rotation_body_from_world * v_world;
  motion.omega = rotation_body_from_world * omega_world;
  motion.accel = rotation_body_from_world * a_world;
  motion.alpha = rotation_body_from_world * alpha_world;
  motion.accel_valid = have_qddot_;

  latest_motion_ = motion;
  latest_motion_valid_ = true;
}

void FtCorrectionNode::publish_debug_wrenches(
  const geometry_msgs::msg::WrenchStamped & source, const RigidBodyMotion & motion,
  const Wrench & gravity, const Wrench & inertial) const
{
  geometry_msgs::msg::WrenchStamped gravity_message;
  gravity_message.header = source.header;
  gravity_message.wrench.force.x = gravity.force.x();
  gravity_message.wrench.force.y = gravity.force.y();
  gravity_message.wrench.force.z = gravity.force.z();
  gravity_message.wrench.torque.x = gravity.torque.x();
  gravity_message.wrench.torque.y = gravity.torque.y();
  gravity_message.wrench.torque.z = gravity.torque.z();
  gravity_wrench_pub_->publish(gravity_message);

  geometry_msgs::msg::WrenchStamped inertial_message;
  inertial_message.header = source.header;
  inertial_message.wrench.force.x = inertial.force.x();
  inertial_message.wrench.force.y = inertial.force.y();
  inertial_message.wrench.force.z = inertial.force.z();
  inertial_message.wrench.torque.x = inertial.torque.x();
  inertial_message.wrench.torque.y = inertial.torque.y();
  inertial_message.wrench.torque.z = inertial.torque.z();
  inertial_wrench_pub_->publish(inertial_message);

  geometry_msgs::msg::TwistStamped twist_message;
  twist_message.header = source.header;
  twist_message.twist.linear.x = motion.velocity.x();
  twist_message.twist.linear.y = motion.velocity.y();
  twist_message.twist.linear.z = motion.velocity.z();
  twist_message.twist.angular.x = motion.omega.x();
  twist_message.twist.angular.y = motion.omega.y();
  twist_message.twist.angular.z = motion.omega.z();
  motion_twist_pub_->publish(twist_message);

  geometry_msgs::msg::AccelStamped accel_message;
  accel_message.header = source.header;
  accel_message.accel.linear.x = motion.accel.x();
  accel_message.accel.linear.y = motion.accel.y();
  accel_message.accel.linear.z = motion.accel.z();
  accel_message.accel.angular.x = motion.alpha.x();
  accel_message.accel.angular.y = motion.alpha.y();
  accel_message.accel.angular.z = motion.alpha.z();
  motion_accel_pub_->publish(accel_message);
}

void FtCorrectionNode::wrench_callback(const geometry_msgs::msg::WrenchStamped & message)
{
  // Keep the physical model in the sensor frame. The output frame is only a
  // lever-arm transformation after compensation.
  const auto sensor_wrench = transform_wrench(message, motion_frame_);
  if (!sensor_wrench) {
    return;
  }

  Wrench corrected{
    tf2::Vector3(
      sensor_wrench->wrench.force.x, sensor_wrench->wrench.force.y, sensor_wrench->wrench.force.z) - bias_force_,
    tf2::Vector3(
      sensor_wrench->wrench.torque.x, sensor_wrench->wrench.torque.y, sensor_wrench->wrench.torque.z) - bias_torque_};

  if (latest_motion_valid_) {
    const Wrench gravity = compute_gravity_wrench(latest_motion_.rotation_body_from_world);
    const Wrench inertial = compute_inertial_wrench(latest_motion_);

    // W_external = W_measured - W_gravity + W_inertial. The sign parameter
    // remains available for sensors whose reported convention is reversed.
    if (enable_gravity_compensation_) {
      corrected.force += compensation_sign_ * gravity.force;
      corrected.torque += compensation_sign_ * gravity.torque;
    }
    if (enable_inertial_compensation_) {
      corrected.force -= compensation_sign_ * inertial.force;
      corrected.torque -= compensation_sign_ * inertial.torque;
    }
    if (publish_debug_topics_) {
      publish_debug_wrenches(*sensor_wrench, latest_motion_, gravity, inertial);
    }
  }

  geometry_msgs::msg::WrenchStamped corrected_message = *sensor_wrench;
  corrected_message.wrench.force.x = corrected.force.x();
  corrected_message.wrench.force.y = corrected.force.y();
  corrected_message.wrench.force.z = corrected.force.z();
  corrected_message.wrench.torque.x = corrected.torque.x();
  corrected_message.wrench.torque.y = corrected.torque.y();
  corrected_message.wrench.torque.z = corrected.torque.z();

  const auto output = transform_wrench(corrected_message, target_frame_);
  if (!output) {
    return;
  }

  publisher_->publish(*output);
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FtCorrectionNode>());
  rclcpp::shutdown();
  return 0;
}

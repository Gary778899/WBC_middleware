#include "locomotion_wrapper/hardware_wrapper_node.hpp"

#include <chrono>
#include <memory>
#include <utility>

#include <vector>

using namespace std::chrono_literals;

namespace locomotion_wrapper
{

HardwareWrapperNode::HardwareWrapperNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("hardware_wrapper_node", options)
{
  const auto sensor_qos = rclcpp::SensorDataQoS();
  // Match vendor sensor stream behavior (best-effort/high-rate) to avoid QoS incompatibility.
  const auto vendor_qos = rclcpp::SensorDataQoS();

  joint_state_topic_ = this->declare_parameter<std::string>(
    "joint_state_topic", "/humanoid/joint_states");
  imu_topic_ = this->declare_parameter<std::string>("imu_topic", "/humanoid/imu");
  head_joint_state_topic_ = this->declare_parameter<std::string>(
    "head_joint_state_topic", "/aima/hal/joint/head/state");
  arm_joint_state_topic_ = this->declare_parameter<std::string>(
    "arm_joint_state_topic", "/aima/hal/joint/arm/state");
  waist_joint_state_topic_ = this->declare_parameter<std::string>(
    "waist_joint_state_topic", "/aima/hal/joint/waist/state");
  leg_joint_state_topic_ = this->declare_parameter<std::string>(
    "leg_joint_state_topic", "/aima/hal/joint/leg/state");

  joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
    joint_state_topic_,
    sensor_qos);
  imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(imu_topic_, sensor_qos);

  head_joint_state_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  arm_joint_state_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  waist_joint_state_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  leg_joint_state_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  imu_state_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  joint_publish_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  imu_publish_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  rclcpp::SubscriptionOptions head_joint_options;
  head_joint_options.callback_group = head_joint_state_cb_group_;
  head_joint_state_sub_ = this->create_subscription<aimdk_msgs::msg::JointStateArray>(
    head_joint_state_topic_,
    vendor_qos,
    std::bind(&HardwareWrapperNode::head_joint_state_callback, this, std::placeholders::_1),
    head_joint_options);

  rclcpp::SubscriptionOptions arm_joint_options;
  arm_joint_options.callback_group = arm_joint_state_cb_group_;
  arm_joint_state_sub_ = this->create_subscription<aimdk_msgs::msg::JointStateArray>(
    arm_joint_state_topic_,
    vendor_qos,
    std::bind(&HardwareWrapperNode::arm_joint_state_callback, this, std::placeholders::_1),
    arm_joint_options);

  rclcpp::SubscriptionOptions waist_joint_options;
  waist_joint_options.callback_group = waist_joint_state_cb_group_;
  waist_joint_state_sub_ = this->create_subscription<aimdk_msgs::msg::JointStateArray>(
    waist_joint_state_topic_,
    vendor_qos,
    std::bind(&HardwareWrapperNode::waist_joint_state_callback, this, std::placeholders::_1),
    waist_joint_options);

  rclcpp::SubscriptionOptions leg_joint_options;
  leg_joint_options.callback_group = leg_joint_state_cb_group_;
  leg_joint_state_sub_ = this->create_subscription<aimdk_msgs::msg::JointStateArray>(
    leg_joint_state_topic_,
    vendor_qos,
    std::bind(&HardwareWrapperNode::leg_joint_state_callback, this, std::placeholders::_1),
    leg_joint_options);

  rclcpp::SubscriptionOptions imu_options;
  imu_options.callback_group = imu_state_cb_group_;
  imu_state_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
    "/aima/hal/imu/chest/state",
    vendor_qos,
    std::bind(&HardwareWrapperNode::imu_state_callback, this, std::placeholders::_1),
    imu_options);

  // Separate high-rate timers allow the executor to schedule both sensor pipelines independently.
  joint_timer_ = this->create_wall_timer(
    2ms,
    std::bind(&HardwareWrapperNode::joint_timer_callback, this),
    joint_publish_cb_group_);

  imu_timer_ = this->create_wall_timer(
    2ms,
    std::bind(&HardwareWrapperNode::imu_timer_callback, this),
    imu_publish_cb_group_);

  RCLCPP_INFO(
    this->get_logger(),
    "Read-only hardware observer started. Subscribing to vendor state topics and publishing JointState/Imu at 500Hz.");
}

void HardwareWrapperNode::head_joint_state_callback(
  const aimdk_msgs::msg::JointStateArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(sdk_read_mutex_);
  head_joint_state_cache_ = *msg;
}

void HardwareWrapperNode::arm_joint_state_callback(
  const aimdk_msgs::msg::JointStateArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(sdk_read_mutex_);
  arm_joint_state_cache_ = *msg;
}

void HardwareWrapperNode::waist_joint_state_callback(
  const aimdk_msgs::msg::JointStateArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(sdk_read_mutex_);
  waist_joint_state_cache_ = *msg;
}

void HardwareWrapperNode::leg_joint_state_callback(
  const aimdk_msgs::msg::JointStateArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(sdk_read_mutex_);
  leg_joint_state_cache_ = *msg;
}

void HardwareWrapperNode::imu_state_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(sdk_read_mutex_);
  imu_state_cache_ = *msg;
}

void HardwareWrapperNode::joint_timer_callback()
{
  sensor_msgs::msg::JointState joint_msg;
  if (!compose_joint_state_message(joint_msg)) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      2000,
      "No vendor joint state data received yet; skipping publish.");
    return;
  }

  joint_state_pub_->publish(joint_msg);
}

void HardwareWrapperNode::imu_timer_callback()
{
  sensor_msgs::msg::Imu imu_msg;
  if (!copy_imu_message(imu_msg)) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      2000,
      "No vendor IMU data received yet; skipping publish.");
    return;
  }

  imu_pub_->publish(imu_msg);
}

bool HardwareWrapperNode::compose_joint_state_message(
  sensor_msgs::msg::JointState & joint_state_msg)
{
  std::lock_guard<std::mutex> lock(sdk_read_mutex_);

  if (
    !head_joint_state_cache_ && !arm_joint_state_cache_ &&
    !waist_joint_state_cache_ && !leg_joint_state_cache_)
  {
    return false;
  }

  joint_state_msg = sensor_msgs::msg::JointState();
  joint_state_msg.header.stamp = this->now();

  const auto reserve_joint_count =
    [&](const std::optional<aimdk_msgs::msg::JointStateArray> & source) {
      return source ? source->joints.size() : std::size_t{0};
    };

  const std::size_t total_joints =
    reserve_joint_count(head_joint_state_cache_) +
    reserve_joint_count(arm_joint_state_cache_) +
    reserve_joint_count(waist_joint_state_cache_) +
    reserve_joint_count(leg_joint_state_cache_);

  joint_state_msg.name.reserve(total_joints);
  joint_state_msg.position.reserve(total_joints);
  joint_state_msg.velocity.reserve(total_joints);
  joint_state_msg.effort.reserve(total_joints);

  append_joint_group(head_joint_state_cache_, joint_state_msg);
  append_joint_group(arm_joint_state_cache_, joint_state_msg);
  append_joint_group(waist_joint_state_cache_, joint_state_msg);
  append_joint_group(leg_joint_state_cache_, joint_state_msg);

  return !joint_state_msg.name.empty();
}

bool HardwareWrapperNode::copy_imu_message(sensor_msgs::msg::Imu & imu_msg)
{
  std::lock_guard<std::mutex> lock(sdk_read_mutex_);

  if (!imu_state_cache_) {
    return false;
  }

  imu_msg = *imu_state_cache_;
  imu_msg.header.stamp = this->now();
  return true;
}

void HardwareWrapperNode::append_joint_group(
  const std::optional<aimdk_msgs::msg::JointStateArray> & source,
  sensor_msgs::msg::JointState & destination)
{
  if (!source) {
    return;
  }

  for (const auto & joint : source->joints) {
    destination.name.push_back(joint.name);
    destination.position.push_back(joint.position);
    destination.velocity.push_back(joint.velocity);
    destination.effort.push_back(joint.effort);
  }
}

}  // namespace locomotion_wrapper

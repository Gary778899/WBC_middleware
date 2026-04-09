#ifndef LOCOMOTION_WRAPPER__HARDWARE_WRAPPER_NODE_HPP_
#define LOCOMOTION_WRAPPER__HARDWARE_WRAPPER_NODE_HPP_

#include <optional>
#include <mutex>

#include "aimdk_msgs/msg/joint_state_array.hpp"

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace locomotion_wrapper
{

class HardwareWrapperNode : public rclcpp::Node
{
public:
  explicit HardwareWrapperNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void head_joint_state_callback(const aimdk_msgs::msg::JointStateArray::SharedPtr msg);
  void arm_joint_state_callback(const aimdk_msgs::msg::JointStateArray::SharedPtr msg);
  void waist_joint_state_callback(const aimdk_msgs::msg::JointStateArray::SharedPtr msg);
  void leg_joint_state_callback(const aimdk_msgs::msg::JointStateArray::SharedPtr msg);
  void imu_state_callback(const sensor_msgs::msg::Imu::SharedPtr msg);

  void joint_timer_callback();
  void imu_timer_callback();

  bool compose_joint_state_message(sensor_msgs::msg::JointState & joint_state_msg);
  bool copy_imu_message(sensor_msgs::msg::Imu & imu_msg);

  static void append_joint_group(
    const std::optional<aimdk_msgs::msg::JointStateArray> & source,
    sensor_msgs::msg::JointState & destination);

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;

  rclcpp::Subscription<aimdk_msgs::msg::JointStateArray>::SharedPtr head_joint_state_sub_;
  rclcpp::Subscription<aimdk_msgs::msg::JointStateArray>::SharedPtr arm_joint_state_sub_;
  rclcpp::Subscription<aimdk_msgs::msg::JointStateArray>::SharedPtr waist_joint_state_sub_;
  rclcpp::Subscription<aimdk_msgs::msg::JointStateArray>::SharedPtr leg_joint_state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_state_sub_;

  rclcpp::CallbackGroup::SharedPtr head_joint_state_cb_group_;
  rclcpp::CallbackGroup::SharedPtr arm_joint_state_cb_group_;
  rclcpp::CallbackGroup::SharedPtr waist_joint_state_cb_group_;
  rclcpp::CallbackGroup::SharedPtr leg_joint_state_cb_group_;
  rclcpp::CallbackGroup::SharedPtr imu_state_cb_group_;
  rclcpp::CallbackGroup::SharedPtr joint_publish_cb_group_;
  rclcpp::CallbackGroup::SharedPtr imu_publish_cb_group_;

  rclcpp::TimerBase::SharedPtr joint_timer_;
  rclcpp::TimerBase::SharedPtr imu_timer_;

  std::optional<aimdk_msgs::msg::JointStateArray> head_joint_state_cache_;
  std::optional<aimdk_msgs::msg::JointStateArray> arm_joint_state_cache_;
  std::optional<aimdk_msgs::msg::JointStateArray> waist_joint_state_cache_;
  std::optional<aimdk_msgs::msg::JointStateArray> leg_joint_state_cache_;
  std::optional<sensor_msgs::msg::Imu> imu_state_cache_;

  std::string joint_state_topic_;
  std::string imu_topic_;
  std::string head_joint_state_topic_;
  std::string arm_joint_state_topic_;
  std::string waist_joint_state_topic_;
  std::string leg_joint_state_topic_;

  // Guards concurrent cache updates from subscriptions and publishes from timers.
  std::mutex sdk_read_mutex_;
};

}  // namespace locomotion_wrapper

#endif  // LOCOMOTION_WRAPPER__HARDWARE_WRAPPER_NODE_HPP_

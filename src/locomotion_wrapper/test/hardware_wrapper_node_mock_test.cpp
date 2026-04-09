#include <condition_variable>
#include <chrono>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "aimdk_msgs/msg/joint_state_array.hpp"
#include "locomotion_wrapper/hardware_wrapper_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include <gtest/gtest.h>

using namespace std::chrono_literals;

namespace
{

class MockOutputCapture
{
public:
  void joint_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_joint_msg_ = *msg;
    joint_received_ = true;
    condition_variable_.notify_all();
  }

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_imu_msg_ = *msg;
    imu_received_ = true;
    condition_variable_.notify_all();
  }

  bool wait_for_messages(std::chrono::milliseconds timeout)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return condition_variable_.wait_for(
      lock, timeout, [&]() {
        return joint_received_ && imu_received_;
      });
  }

  sensor_msgs::msg::JointState joint_message() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_joint_msg_;
  }

  sensor_msgs::msg::Imu imu_message() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_imu_msg_;
  }

private:
  mutable std::mutex mutex_;
  std::condition_variable condition_variable_;
  sensor_msgs::msg::JointState last_joint_msg_;
  sensor_msgs::msg::Imu last_imu_msg_;
  bool joint_received_ = false;
  bool imu_received_ = false;
};

aimdk_msgs::msg::JointStateArray make_joint_group(
  const std::string & name,
  double position,
  double velocity,
  double effort)
{
  aimdk_msgs::msg::JointStateArray message;
  message.joints.resize(1);
  message.joints[0].name = name;
  message.joints[0].position = position;
  message.joints[0].velocity = velocity;
  message.joints[0].effort = effort;
  message.joints[0].coil_temp = 0;
  message.joints[0].motor_temp = 0;
  message.joints[0].motor_vol = 0;
  return message;
}

sensor_msgs::msg::Imu make_imu_message()
{
  sensor_msgs::msg::Imu message;
  message.orientation.w = 1.0;
  message.orientation.x = 0.1;
  message.orientation.y = 0.2;
  message.orientation.z = 0.3;
  message.angular_velocity.x = 1.0;
  message.angular_velocity.y = 2.0;
  message.angular_velocity.z = 3.0;
  message.linear_acceleration.x = 4.0;
  message.linear_acceleration.y = 5.0;
  message.linear_acceleration.z = 6.0;
  return message;
}

}  // namespace

TEST(HardwareWrapperNodeMockTest, RepublishesVendorStateTopics)
{
  auto wrapper_node = std::make_shared<locomotion_wrapper::HardwareWrapperNode>();
  auto io_node = std::make_shared<rclcpp::Node>("hardware_wrapper_node_mock_io");

  auto vendor_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().transient_local();
  auto sensor_qos = rclcpp::SensorDataQoS();

  auto head_pub = io_node->create_publisher<aimdk_msgs::msg::JointStateArray>(
    "/aima/hal/joint/head/state", vendor_qos);
  auto arm_pub = io_node->create_publisher<aimdk_msgs::msg::JointStateArray>(
    "/aima/hal/joint/arm/state", vendor_qos);
  auto waist_pub = io_node->create_publisher<aimdk_msgs::msg::JointStateArray>(
    "/aima/hal/joint/waist/state", vendor_qos);
  auto leg_pub = io_node->create_publisher<aimdk_msgs::msg::JointStateArray>(
    "/aima/hal/joint/leg/state", vendor_qos);
  auto imu_pub = io_node->create_publisher<sensor_msgs::msg::Imu>(
    "/aima/hal/imu/chest/state", vendor_qos);

  MockOutputCapture output_capture;
  auto joint_sub = io_node->create_subscription<sensor_msgs::msg::JointState>(
    "/humanoid/joint_states",
    sensor_qos,
    [&](const sensor_msgs::msg::JointState::SharedPtr msg) {
      output_capture.joint_callback(msg);
    });
  auto imu_sub = io_node->create_subscription<sensor_msgs::msg::Imu>(
    "/humanoid/imu",
    sensor_qos,
    [&](const sensor_msgs::msg::Imu::SharedPtr msg) {
      output_capture.imu_callback(msg);
    });

  (void)joint_sub;
  (void)imu_sub;

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2U);
  executor.add_node(wrapper_node);
  executor.add_node(io_node);

  std::thread spin_thread([&executor]() {
      executor.spin();
    });

  const auto head_msg = make_joint_group("head_yaw", 0.10, 0.20, 0.30);
  const auto arm_msg = make_joint_group("arm_joint", 1.10, 1.20, 1.30);
  const auto waist_msg = make_joint_group("waist_joint", 2.10, 2.20, 2.30);
  const auto leg_msg = make_joint_group("leg_joint", 3.10, 3.20, 3.30);
  const auto imu_msg = make_imu_message();

  for (int i = 0; i < 20; ++i) {
    head_pub->publish(head_msg);
    arm_pub->publish(arm_msg);
    waist_pub->publish(waist_msg);
    leg_pub->publish(leg_msg);
    imu_pub->publish(imu_msg);
    std::this_thread::sleep_for(10ms);
    if (output_capture.wait_for_messages(10ms)) {
      break;
    }
  }

  ASSERT_TRUE(output_capture.wait_for_messages(1500ms));

  const auto joint_output = output_capture.joint_message();
  ASSERT_EQ(joint_output.name.size(), 4U);
  ASSERT_EQ(joint_output.position.size(), 4U);
  ASSERT_EQ(joint_output.velocity.size(), 4U);
  ASSERT_EQ(joint_output.effort.size(), 4U);
  EXPECT_EQ(joint_output.name[0], "head_yaw");
  EXPECT_EQ(joint_output.name[1], "arm_joint");
  EXPECT_EQ(joint_output.name[2], "waist_joint");
  EXPECT_EQ(joint_output.name[3], "leg_joint");
  EXPECT_DOUBLE_EQ(joint_output.position[0], 0.10);
  EXPECT_DOUBLE_EQ(joint_output.position[1], 1.10);
  EXPECT_DOUBLE_EQ(joint_output.position[2], 2.10);
  EXPECT_DOUBLE_EQ(joint_output.position[3], 3.10);

  const auto imu_output = output_capture.imu_message();
  EXPECT_DOUBLE_EQ(imu_output.orientation.w, 1.0);
  EXPECT_DOUBLE_EQ(imu_output.orientation.x, 0.1);
  EXPECT_DOUBLE_EQ(imu_output.angular_velocity.z, 3.0);
  EXPECT_DOUBLE_EQ(imu_output.linear_acceleration.z, 6.0);

  executor.cancel();
  spin_thread.join();
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

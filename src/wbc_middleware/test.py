#!/usr/bin/env python3
import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu
from aimdk_msgs.msg import JointStateArray, JointCommandArray, JointCommand

JOINT_ORDER = [
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint"
]

command_qos = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10
)

def get_gravity_orientation_xyzw(quaternion):
    qx, qy, qz, qw = quaternion
    gravity_orientation = np.zeros(3)
    gravity_orientation[0] = 2 * (-qz * qx + qw * qy)
    gravity_orientation[1] = -2 * (qz * qy + qw * qx)
    gravity_orientation[2] = 1 - 2 * (qw * qw + qz * qz)
    return gravity_orientation

class ScalingValues:
    def __init__(self):
        self.ang_vel = 0.25
        self.dof_pos = 1.0
        self.dof_vel = 0.05
        self.commands_scale = np.array([2.0, 2.0, 0.25]) # x, y, yaw

class RobotState:
    def __init__(self):
        self.quat = np.array([0.0, 0.0, 0.0, 1.0])
        self.gyro = np.zeros(3)
        self.joint_pos = np.zeros(12)
        self.joint_vel = np.zeros(12)
        self.last_action = np.zeros(12)
        self.vendor_command = np.zeros(12)
        self.default_joint_dict = {
            'left_hip_pitch_joint' : -0.248, 'left_hip_roll_joint' : 0.0, 'left_hip_yaw_joint' : 0.0,
            'left_knee_joint' : 0.5303, 'left_ankle_pitch_joint' : -0.2823, 'left_ankle_roll_joint' : 0.0,
            'right_hip_pitch_joint' : -0.248, 'right_hip_roll_joint' : 0.0, 'right_hip_yaw_joint' : 0.0,
            'right_knee_joint' : 0.5303, 'right_ankle_pitch_joint': -0.2823, 'right_ankle_roll_joint' : 0.0,
        }

class ControlMiddleware(Node):
    def __init__(self):
        super().__init__('control_middleware')
        self.state = RobotState()
        self.scales = ScalingValues()
        
        # Mapping and default pose array
        self.joint_name_to_index = {name: i for i, name in enumerate(JOINT_ORDER)}
        self.default_dof_pos = np.array([self.state.default_joint_dict[name] for name in JOINT_ORDER])
        
        # Policy inputs
        self.commands = np.zeros(3) # x_vel, y_vel, yaw_vel
        self.phase = 0.0
        
        self.imu_ready = False
        self.joints_ready = False

        self.create_subscription(Imu, '/aima/hal/imu/torso/state', self.imu_callback, qos_profile_sensor_data)
        self.create_subscription(JointStateArray, '/aima/hal/joint/leg/state', self.joint_state_callback, qos_profile_sensor_data)
        self.create_subscription(JointCommandArray, '/aima/hal/joint/leg/command', self.vendor_command_callback, command_qos)
        self.timer = self.create_timer(0.02, self._control_loop)
        self.get_logger().info("Middleware started. Building observations...")

    def imu_callback(self, msg):
        self.state.quat = np.array([msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w])
        self.state.gyro = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        self.imu_ready = True

    def joint_state_callback(self, msg: JointStateArray):
        for joint_data in msg.joints:
            if joint_data.name in self.joint_name_to_index:
                idx = self.joint_name_to_index[joint_data.name]
                self.state.joint_pos[idx] = joint_data.position
                self.state.joint_vel[idx] = joint_data.velocity
        self.joints_ready = True

    def vendor_command_callback(self, msg: JointCommandArray):
            """Logic: Capture what the vendor controller is currently commanding."""
            for cmd in msg.joints:
                if cmd.name in self.joint_name_to_index:
                    idx = self.joint_name_to_index[cmd.name]
                    self.state.vendor_command[idx] = cmd.position    
                    
    def _control_loop(self):
        if not (self.imu_ready and self.joints_ready):
            return
        
        # Update your phase here (example: 50Hz step)
        self.phase = (self.phase + 0.02) % (2 * np.pi)
        
        # Build the vector
        obs = self.build_observations()

    def build_observations(self):
        # 1. IMU Math 
        prop_gravity = get_gravity_orientation_xyzw(self.state.quat)
        base_ang_vel = self.state.gyro * self.scales.ang_vel
        
        # 2. Joint Math (Vectorized)
        dof_pos_obs = (self.state.joint_pos - self.default_dof_pos) * self.scales.dof_pos
        dof_vel_obs = self.state.joint_vel * self.scales.dof_vel
            
        # 3. Concatenate (47 dims total)
        obs = np.concatenate([
            base_ang_vel,             # 3
            prop_gravity,             # 3
            self.commands * self.scales.commands_scale, # 3
            dof_pos_obs,              # 12
            dof_vel_obs,              # 12
            self.state.last_action,   # 12
            [np.sin(self.phase), np.cos(self.phase)] # 2
        ]).astype(np.float32).reshape(1, -1)

        # 4. Logger Output (Summarized for readability)
        self.get_logger().info(
            f"OBS OK | Grav: {prop_gravity[0]:.2f},{prop_gravity[1]:.2f},{prop_gravity[2]:.2f} | "
            f"Knee_L/R: {self.state.joint_pos[3]:.2f}/{self.state.joint_pos[9]:.2f} | "
            f"Phase_S: {np.sin(self.phase):.2f}"
        )       
        return obs

def main():
    rclpy.init()
    node = ControlMiddleware()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
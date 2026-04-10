from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    bag_root_dir_arg = DeclareLaunchArgument(
        "bag_root_dir",
        default_value="./rosbags",
        description="Root directory where timestamped MCAP bag folders are created.",
    )

    bag_root_dir_config = LaunchConfiguration("bag_root_dir")

    # Hardware Wrapper Node
    hardware_wrapper_node = Node(
        package='locomotion_wrapper',
        executable='hardware_wrapper_node',
        output='screen'
    )

    # Data Collection Node
    data_collection_node = Node(
        package='data_collection_edge_agent', # (Replace with your actual package name)
        executable='data_collection_edge_agent_node',
        output='screen',
        remappings=[
            ('/joint_states', '/humanoid/joint_states'),
            ('/imu/data', '/humanoid/imu')
        ],
        parameters=[{
            'bag_root_dir': bag_root_dir_config
        }]
    )

    return LaunchDescription([
        bag_root_dir_arg,
        hardware_wrapper_node,
        data_collection_node
    ])

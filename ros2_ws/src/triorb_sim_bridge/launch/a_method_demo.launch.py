from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    prefix = LaunchConfiguration("ros_prefix")
    return LaunchDescription([
        DeclareLaunchArgument("ros_prefix", default_value="/triorb01"),
        DeclareLaunchArgument("mission", default_value="true", description="run the A-method R1 cycle"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("cart_id", default_value="100"),
        DeclareLaunchArgument("isaac_port", default_value="24100"),
        DeclareLaunchArgument("log_dir", default_value="", description="flight-recorder folder (trajectory.csv, events.csv)"),
        Node(package="triorb_sim_bridge", executable="isaac_link", name="isaac_link", output="screen",
             parameters=[{"port": LaunchConfiguration("isaac_port"), "ns": "triorb01"}]),
        Node(package="triorb_sim_bridge", executable="api_emulator", name="triorb_api_emulator", output="screen",
             parameters=[{"ros_prefix": prefix, "sim_ns": "triorb01"}]),
        Node(package="triorb_sim_bridge", executable="a_method_mission", name="a_method_mission", output="screen",
             parameters=[{"ros_prefix": prefix, "cart_id": LaunchConfiguration("cart_id"),
                          "log_dir": ParameterValue(LaunchConfiguration("log_dir"), value_type=str)}],
             condition=IfCondition(LaunchConfiguration("mission"))),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
             arguments=["-d", PathJoinSubstitution([FindPackageShare("triorb_sim_bridge"), "config", "triorb_sim.rviz"])],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])

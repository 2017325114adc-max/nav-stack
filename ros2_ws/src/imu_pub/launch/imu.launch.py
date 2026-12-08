from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():

    file_path = LaunchConfiguration("file_path")
    rate_hz = LaunchConfiguration("rate_hz")
    
    return LaunchDescription([
        DeclareLaunchArgument(
            "file_path",
            description="Absolute path to the IMU CSV file",),
        DeclareLaunchArgument(
            "rate_hz",
            default_value="10.0",
            description="IMU replay rate in Hz",),

        Node(
            package = "imu_pub",
            executable = "imu_check",
            output = "screen",
        ),

        Node(
            package = "imu_pub",
            executable = "imu_replay",
            output = "screen",
            parameters = [{
                "file_path":
                ParameterValue(file_path,
                value_type = str),
                "rate_hz":
                ParameterValue(rate_hz,
                value_type = float),
            }]
        ),

    ])


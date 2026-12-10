from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('cloud_topic', default_value='/cloud_registered_body'),
        DeclareLaunchArgument('robot_frame', default_value='base_link'),
        DeclareLaunchArgument('gravity_frame', default_value='map'),
        DeclareLaunchArgument('min_points_per_cell', default_value='2'),
        DeclareLaunchArgument('obstacle_height', default_value='0.20'),
        DeclareLaunchArgument('flat_height_tolerance', default_value='0.02'),
        Node(
            package='local_elevation_map',
            executable='local_elevation_map_node',
            output='screen',
            remappings=[('/cloud_registered_body', LaunchConfiguration('cloud_topic'))],
            parameters=[{
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'robot_frame': LaunchConfiguration('robot_frame'),
                'gravity_frame': LaunchConfiguration('gravity_frame'),
                'min_points_per_cell': ParameterValue(
                    LaunchConfiguration('min_points_per_cell'), value_type=int),
                'obstacle_height': ParameterValue(
                    LaunchConfiguration('obstacle_height'), value_type=float),
                'flat_height_tolerance': ParameterValue(
                    LaunchConfiguration('flat_height_tolerance'), value_type=float),
            }],
        ),
    ])

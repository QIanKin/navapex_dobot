from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('cloud_topic', default_value='/cloud_registered_body'),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('robot_frame', default_value='base_link'),
        DeclareLaunchArgument('gravity_frame', default_value='map'),
        DeclareLaunchArgument('length', default_value='8.0'),
        DeclareLaunchArgument('resolution', default_value='0.05'),
        DeclareLaunchArgument('min_range', default_value='0.40'),
        DeclareLaunchArgument('max_range', default_value='4.0'),
        DeclareLaunchArgument('min_relative_z', default_value='-1.20'),
        DeclareLaunchArgument('max_relative_z', default_value='1.50'),
        DeclareLaunchArgument('min_points_per_cell', default_value='1'),
        DeclareLaunchArgument('observation_timeout', default_value='1.0'),
        DeclareLaunchArgument('obstacle_height', default_value='0.20'),
        DeclareLaunchArgument('fill_elevation_gaps', default_value='true'),
        Node(
            package='local_elevation_map',
            executable='local_elevation_map_node',
            output='screen',
            remappings=[('/cloud_registered_body', LaunchConfiguration('cloud_topic'))],
            parameters=[{
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'odom_frame': LaunchConfiguration('odom_frame'),
                'robot_frame': LaunchConfiguration('robot_frame'),
                'gravity_frame': LaunchConfiguration('gravity_frame'),
                'length': ParameterValue(LaunchConfiguration('length'), value_type=float),
                'resolution': ParameterValue(LaunchConfiguration('resolution'), value_type=float),
                'min_range': ParameterValue(LaunchConfiguration('min_range'), value_type=float),
                'max_range': ParameterValue(LaunchConfiguration('max_range'), value_type=float),
                'min_relative_z': ParameterValue(
                    LaunchConfiguration('min_relative_z'), value_type=float),
                'max_relative_z': ParameterValue(
                    LaunchConfiguration('max_relative_z'), value_type=float),
                'min_points_per_cell': ParameterValue(
                    LaunchConfiguration('min_points_per_cell'), value_type=int),
                'observation_timeout': ParameterValue(
                    LaunchConfiguration('observation_timeout'), value_type=float),
                'obstacle_height': ParameterValue(
                    LaunchConfiguration('obstacle_height'), value_type=float),
                'fill_elevation_gaps': ParameterValue(
                    LaunchConfiguration('fill_elevation_gaps'), value_type=bool),
            }],
        ),
    ])

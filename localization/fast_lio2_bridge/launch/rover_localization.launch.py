from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
    rover_launch = PathJoinSubstitution([
        FindPackageShare('fast_lio2_bridge'), 'launch', 'rover_mapping.launch.py',
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'map_file_path', default_value='',
            description='Saved PCD. Defaults to localization/map/map.pcd in the source checkout.',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'start_lidar', default_value='true',
            description='Start the Dobot Release MID-360S driver.',
        ),
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz on this machine.'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rover_launch),
            launch_arguments={
                'localization_mode': 'true',
                'publish_odom_tf': 'true',
                'map_file_path': LaunchConfiguration('map_file_path'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'start_lidar': LaunchConfiguration('start_lidar'),
                'rviz': LaunchConfiguration('rviz'),
            }.items(),
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='body_to_base_link',
            output='screen',
            # Compose the MID-360 body-to-LiDAR transform with the inverse of the driver mount.
            arguments=[
                '--x', '-0.011', '--y', '-0.09184', '--z', '-0.11136',
                '--qz', '-0.7071067811865476', '--qw', '0.7071067811865476',
                '--frame-id', 'body', '--child-frame-id', 'base_link',
            ],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        ),
    ])

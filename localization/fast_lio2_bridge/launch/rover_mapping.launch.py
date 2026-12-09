from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    mapping_launch = PathJoinSubstitution([
        FindPackageShare('fast_lio'), 'launch', 'mapping.launch.py',
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'map_file_path',
            default_value='',
            description='PCD path. Defaults to localization/map/map.pcd in the source checkout.',
        ),
        DeclareLaunchArgument('localization_mode', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='fast_lio2_bridge',
            executable='fast_lio2_bridge_node',
            output='screen',
        ),
        GroupAction(actions=[
            SetRemap(
                src='/livox/imu',
                dst='/livox_Lidar_node/imu/raw_data',
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(mapping_launch),
                launch_arguments={
                    'rviz': 'false',
                    'map_file_path': LaunchConfiguration('map_file_path'),
                    'localization_mode': LaunchConfiguration('localization_mode'),
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                }.items(),
            ),
        ]),
    ])

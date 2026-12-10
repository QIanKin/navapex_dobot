from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare


def launch_rviz(context):
    fixed_frame = 'map' if IfCondition(LaunchConfiguration('localization_mode')).evaluate(context) else 'camera_init'
    config = PathJoinSubstitution([FindPackageShare('fast_lio'), 'rviz', 'fastlio.rviz'])
    return [Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', config, '-f', fixed_frame],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        output='screen',
    )]


def generate_launch_description():
    lidar_launch = PathJoinSubstitution([
        FindPackageShare('livox_lidar_node'), 'launch', 'start_node.launch.py',
    ])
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
        DeclareLaunchArgument('publish_odom_tf', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'start_lidar', default_value='true',
            description='Start the Dobot Release MID-360S driver.',
        ),
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz on this machine.'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(lidar_launch),
            condition=IfCondition(LaunchConfiguration('start_lidar')),
        ),
        GroupAction(actions=[
            SetRemap(
                src='/livox/lidar',
                dst='/livox_Lidar_node/xyz/pointcloud',
            ),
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
                    'publish_odom_tf': LaunchConfiguration('publish_odom_tf'),
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                }.items(),
            ),
        ]),
        OpaqueFunction(function=launch_rviz, condition=IfCondition(LaunchConfiguration('rviz'))),
    ])

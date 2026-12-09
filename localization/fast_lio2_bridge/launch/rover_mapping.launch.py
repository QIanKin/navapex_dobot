from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    mapping_launch = PathJoinSubstitution([
        FindPackageShare('fast_lio'), 'launch', 'mapping.launch.py',
    ])

    return LaunchDescription([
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
                launch_arguments={'rviz': 'false'}.items(),
            ),
        ]),
    ])
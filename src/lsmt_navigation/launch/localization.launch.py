import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_ekf_params = os.path.join(
        get_package_share_directory('lsmt_navigation'),
        'config',
        'ekf.yaml',
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (/clock) time',
    )

    ekf_params_arg = DeclareLaunchArgument(
        'ekf_params',
        default_value=default_ekf_params,
        description='Path to YAML parameter file for robot_localization',
    )

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            LaunchConfiguration('ekf_params'),
            {'use_sim_time': use_sim_time},
        ],
        remappings=[
            ('odometry/filtered', '/odom'),
        ],
    )

    navsat_transform_node = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform_node',
        output='screen',
        parameters=[
            LaunchConfiguration('ekf_params'),
            {'use_sim_time': use_sim_time},
        ],
        remappings=[
            ('imu', '/wamv/sensors/imu/imu/data'),
            ('gps/fix', '/wamv/sensors/gps/gps/fix'),
            ('odometry/filtered', '/odom'),
            ('odometry/gps', '/odometry/gps'),
        ],
    )

    map_to_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_tf',
        output='screen',
        arguments=[
            '--x', '0',
            '--y', '0',
            '--z', '0',
            '--roll', '0',
            '--pitch', '0',
            '--yaw', '0',
            '--frame-id', 'map',
            '--child-frame-id', 'odom',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        use_sim_time_arg,
        ekf_params_arg,
        ekf_node,
        navsat_transform_node,
        map_to_odom_tf,
    ])

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_params_file = os.path.join(
        get_package_share_directory('lsmt_control'),
        'config',
        'wamv_params.yaml',
    )

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Path to YAML parameter file for veltarget_toforce',
    )

    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='false',
        description='Launch pid_tuner_gui.py alongside veltarget_toforce',
    )

    use_pose_odom_arg = DeclareLaunchArgument(
        'use_pose_odom',
        default_value='true',
        description='Launch pose_to_odom.py to publish /odom from GPS + IMU',
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (/clock) time',
    )

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    pose_to_odom_node = Node(
        package='lsmt_control',
        executable='pose_to_odom.py',
        name='pose_to_odom',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('use_pose_odom')),
    )

    veltarget_toforce_node = Node(
        package='lsmt_control',
        executable='veltarget_toforce',
        name='veltarget_toforce',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'use_sim_time': use_sim_time},
        ],
    )

    pid_tuner_gui_node = Node(
        package='lsmt_control',
        executable='pid_tuner_gui.py',
        name='pid_tuner_gui',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    return LaunchDescription([
        params_file_arg,
        gui_arg,
        use_pose_odom_arg,
        use_sim_time_arg,
        pose_to_odom_node,
        veltarget_toforce_node,
        pid_tuner_gui_node,
    ])

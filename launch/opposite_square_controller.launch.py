#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    center_x_arg = DeclareLaunchArgument('center_x', default_value='0.0', description='Square center X (ENU)')
    center_y_arg = DeclareLaunchArgument('center_y', default_value='0.0', description='Square center Y (ENU)')
    center_z_arg = DeclareLaunchArgument('center_z', default_value='0.0', description='Square center Z (ENU)')
    diag_arg = DeclareLaunchArgument('diagonal_length', default_value='10.0', description='Square diagonal length (m)')
    yaw_arg = DeclareLaunchArgument('square_yaw_deg', default_value='0.0', description='Square rotation CCW (deg)')
    acc_arg = DeclareLaunchArgument('accept_radius', default_value='0.7', description='Corner acceptance radius (m)')
    rate_arg = DeclareLaunchArgument('publish_rate_hz', default_value='20.0', description='Setpoint publish rate (Hz)')
    pre_arg = DeclareLaunchArgument('preoffboard_setpoints', default_value='40', description='Setpoints before OFFBOARD request')
    align_arg = DeclareLaunchArgument('yaw_align_to_path', default_value='true', description='Align yaw along path')

    node = Node(
        package='multi_rover_controller',
        executable='opposite_square_controller',
        output='screen',
        parameters=[{
            'center_x': LaunchConfiguration('center_x'),
            'center_y': LaunchConfiguration('center_y'),
            'center_z': LaunchConfiguration('center_z'),
            'diagonal_length': LaunchConfiguration('diagonal_length'),
            'square_yaw_deg': LaunchConfiguration('square_yaw_deg'),
            'accept_radius': LaunchConfiguration('accept_radius'),
            'publish_rate_hz': LaunchConfiguration('publish_rate_hz'),
            'preoffboard_setpoints': LaunchConfiguration('preoffboard_setpoints'),
            'yaw_align_to_path': LaunchConfiguration('yaw_align_to_path'),
            # 'namespaces': ['rover1', 'rover2'],  # uses node defaults unless overridden elsewhere
        }]
    )

    return LaunchDescription([
        center_x_arg,
        center_y_arg,
        center_z_arg,
        diag_arg,
        yaw_arg,
        acc_arg,
        rate_arg,
        pre_arg,
        align_arg,
        node,
    ])


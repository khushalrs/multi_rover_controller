#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, ExecuteProcess, TimerAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, EnvironmentVariable, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def rover_group(ns: str, sys_id: int, fcu_bind_port: int, fcu_remote_port: int, pose: str, px4_dir: LaunchConfiguration):
    models_dir = PathJoinSubstitution([px4_dir, 'Tools', 'simulation', 'gz', 'models'])
    pkg_share = FindPackageShare('multi_rover_controller')
    param_file = PathJoinSubstitution([pkg_share, 'config', f'mavros_{ns}.yaml'])
    return GroupAction([
        PushRosNamespace(ns),

        # px4_sitl instance for this rover (uses gz sim)
        ExecuteProcess(
            cmd=[
                'build/px4_sitl_default/bin/px4',
                '-i', str(sys_id - 1)],
            additional_env={
                'PX4_SIM_MODEL': 'gz_r1_rover',
                'MAV_SYS_ID': str(sys_id),
                'PX4_GZ_MODEL_POSE': pose,
                # Gazebo resource search path for PX4-spawned model
                'GZ_SIM_RESOURCE_PATH': models_dir,
                'IGN_GAZEBO_RESOURCE_PATH': models_dir,
            },
            cwd=[px4_dir],
            output='screen',
        ),

        # Delay MAVROS a bit so PX4 is listening
        TimerAction(period=10.0, actions=[
            Node(
                package='mavros',
                executable='mavros_node',
                output='screen',
                arguments=[
                    '--ros-args',
                    '-p', f'fcu_url:=udp://:{fcu_bind_port}@127.0.0.1:{fcu_remote_port}',
                    '-p', f'tgt_system:={sys_id}',
                    '-p', 'fcu_protocol:=v2.0',
                    '-r', f'__ns:=/{ns}'
                ],
                parameters=[{
                    'use_sim_time': True,
                    'tf': {
                        'send': True,
                        'frame_id': f'odom_{ns}',
                        'child_frame_id': f'base_link_{ns}',
                        'rate_limit': 50.0
                    },
                    'local_position': {
                        'tf': {
                            'send': True,
                            'frame_id': f'odom_{ns}',
                            'child_frame_id': f'base_link_{ns}'
                        }
                    }
                }]
            )
        ]),
    ])


def generate_launch_description():
    px4_dir_arg = DeclareLaunchArgument(
        'px4_dir',
        default_value=PathJoinSubstitution([EnvironmentVariable('HOME'), 'drone', 'PX4-Autopilot']),
        description='PX4-Autopilot root directory where px4 binary resides.'
    )
    # Global map->odom anchors (radians). Defaults: identity.
    odom1_x = DeclareLaunchArgument('odom1_x', default_value='0.0')
    odom1_y = DeclareLaunchArgument('odom1_y', default_value='0.0')
    odom1_yaw = DeclareLaunchArgument('odom1_yaw', default_value='0.0')
    odom2_x = DeclareLaunchArgument('odom2_x', default_value='0.0')
    odom2_y = DeclareLaunchArgument('odom2_y', default_value='0.0')
    odom2_yaw = DeclareLaunchArgument('odom2_yaw', default_value='0.0')

    # Ports follow common PX4 multi-vehicle convention: 1454x bind, 1458x remote
    px4_dir = LaunchConfiguration('px4_dir')

    rover1 = rover_group(
        ns='rover1', sys_id=1, fcu_bind_port=14540, fcu_remote_port=14580, pose='0,0,0,0,0,0', px4_dir=px4_dir
    )
    rover2 = rover_group(
        ns='rover2', sys_id=2, fcu_bind_port=14541, fcu_remote_port=14581, pose='3,0,0,0,0,0', px4_dir=px4_dir
    )

    # Static TF publishers anchoring odom frames to a shared 'map'
    stf1 = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=[
            LaunchConfiguration('odom1_x'), LaunchConfiguration('odom1_y'), '0.0',
            '0.0', '0.0', LaunchConfiguration('odom1_yaw'),
            'map', 'odom_rover1'
        ]
    )
    stf2 = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=[
            LaunchConfiguration('odom2_x'), LaunchConfiguration('odom2_y'), '0.0',
            '0.0', '0.0', LaunchConfiguration('odom2_yaw'),
            'map', 'odom_rover2'
        ]
    )

    # Always start Gazebo via ros_gz_sim's launcher with empty world
    models_dir = PathJoinSubstitution([px4_dir, 'Tools', 'simulation', 'gz', 'models'])
    set_gz_env_1 = SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', models_dir)
    set_gz_env_2 = SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', models_dir)
    gz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
        ),
        launch_arguments={'gz_args': '-r'}.items(),
    )

    return LaunchDescription([
        px4_dir_arg,
        odom1_x, odom1_y, odom1_yaw,
        odom2_x, odom2_y, odom2_yaw,
        # set_gz_env_1,
        # set_gz_env_2,
        # gz_launch,
        # spawn sequentially after gz brings up the world
        stf1,
        stf2,
        TimerAction(period=5.0, actions=[rover1]),
        TimerAction(period=10.0, actions=[rover2]),
    ])

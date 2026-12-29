#!/usr/bin/env python3
#
# Copyright 2025 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Authors: Sungho Woo, Woojin Wie, Wonho Yun

from ffw_bringup.hand_selection import resolve_hand_models
from ffw_bringup.launch_utils import start_after_success
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler
from launch.actions import IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument('start_rviz', default_value='false',
                              description='Whether to execute rviz2'),
        DeclareLaunchArgument('use_sim', default_value='false',
                              description='Start robot in Gazebo simulation.'),
        DeclareLaunchArgument('use_mock_hardware', default_value='false',
                              description='Use mock hardware mirroring command.'),
        DeclareLaunchArgument('mock_sensor_commands', default_value='false',
                              description='Enable mock sensor commands.'),
        DeclareLaunchArgument('port_name', default_value='/dev/follower',
                              description='Port name for hardware connection.'),
        DeclareLaunchArgument('launch_cameras', default_value='true',
                              description='Whether to launch cameras.'),
        DeclareLaunchArgument('head_camera_type', default_value='zed',
                              choices=['zed', 'realsense'],
                              description='Head camera type. zed for sg2/bg2/sh5/bh5, '
                                          'realsense for w2.'),
        DeclareLaunchArgument('camera_profile', default_value='default',
                              choices=['default', 'data_factory'],
                              description='Camera settings for normal use or Data Factory.'),
        DeclareLaunchArgument('auto_assign_cameras', default_value='false',
                              choices=['true', 'false'],
                              description='Use the manual camera YAML or automatic assignment.'),
        DeclareLaunchArgument('init_position', default_value='true',
                              description='Whether to launch the init_position node.'),
        DeclareLaunchArgument('model', default_value='ffw_bh5_rev1_follower',
                              description='Robot model name.'),
        DeclareLaunchArgument('hand', default_value='auto',
                              choices=['auto', 'hx5_d20_rev2', 'hx5_d20_rev3'],
                              description='Detect fingertip revisions or select manually.'),
        DeclareLaunchArgument('hand_left', default_value=LaunchConfiguration('hand'),
                              choices=['auto', 'hx5_d20_rev2', 'hx5_d20_rev3'],
                              description='Left hand model; defaults to hand.'),
        DeclareLaunchArgument('hand_right', default_value=LaunchConfiguration('hand'),
                              choices=['auto', 'hx5_d20_rev2', 'hx5_d20_rev3'],
                              description='Right hand model; defaults to hand.'),
        DeclareLaunchArgument('use_head_eef_tracker', default_value='false',
                              description='Whether to launch the head EEF tracker node.'),
        DeclareLaunchArgument(
            'init_position_file',
            default_value='ffw_bh5_follower_initial_positions.yaml',
            description='Initial position file.'),
        DeclareLaunchArgument(
            'ros2_control_type',
            default_value='ffw_bh5_follower',
            description='Type of ros2_control',
        ),
    ]

    start_rviz = LaunchConfiguration('start_rviz')
    use_sim = LaunchConfiguration('use_sim')
    use_mock_hardware = LaunchConfiguration('use_mock_hardware')
    mock_sensor_commands = LaunchConfiguration('mock_sensor_commands')
    port_name = LaunchConfiguration('port_name')
    launch_cameras = LaunchConfiguration('launch_cameras')
    head_camera_type = LaunchConfiguration('head_camera_type')
    auto_assign_cameras = LaunchConfiguration('auto_assign_cameras')
    init_position = LaunchConfiguration('init_position')
    model = LaunchConfiguration('model')
    hand_left = LaunchConfiguration('hand_left')
    hand_right = LaunchConfiguration('hand_right')
    use_head_eef_tracker = LaunchConfiguration('use_head_eef_tracker')
    init_position_file = LaunchConfiguration('init_position_file')
    ros2_control_type = LaunchConfiguration('ros2_control_type')

    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ',
        PathJoinSubstitution([FindPackageShare('ffw_description'),
                              'urdf',
                              model,
                              'ffw_bh5_follower.urdf.xacro']),
        ' ',
        'use_sim:=', use_sim,
        ' ',
        'use_mock_hardware:=', use_mock_hardware,
        ' ',
        'mock_sensor_commands:=', mock_sensor_commands,
        ' ',
        'port_name:=', port_name,
        ' ',
        'model:=', model,
        ' ',
        'hand_left:=', hand_left,
        ' ',
        'hand_right:=', hand_right,
        ' ',
        'init_position_file:=', init_position_file,
        ' ',
        'ros2_control_type:=', ros2_control_type,
    ])

    controller_manager_config = PathJoinSubstitution([
        FindPackageShare('ffw_bringup'), 'config', model,
        'ffw_bh5_follower_ai_hardware_controller.yaml'
    ])
    left_hand_controller_config = PathJoinSubstitution([
        FindPackageShare('ffw_bringup'), 'config', 'common',
        [hand_left, '_left_controllers.yaml']
    ])
    right_hand_controller_config = PathJoinSubstitution([
        FindPackageShare('ffw_bringup'), 'config', 'common',
        [hand_right, '_right_controllers.yaml']
    ])
    rviz_config_file = PathJoinSubstitution([
        FindPackageShare('ffw_description'), 'rviz', 'ffw_bh5.rviz'
    ])

    robot_description = {'robot_description': robot_description_content}

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, controller_manager_config,
                    left_hand_controller_config, right_hand_controller_config],
        output='both',
        condition=UnlessCondition(use_sim),
    )

    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description, {'use_sim_time': use_sim}],
        output='screen'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen',
        condition=IfCondition(start_rviz)
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen'
    )

    robot_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            '--controller-ros-args',
            '-r /arm_l_controller/joint_trajectory:='
            '/leader/joint_trajectory_command_broadcaster_left/joint_trajectory',
            '--controller-ros-args',
            '-r /arm_r_controller/joint_trajectory:='
            '/leader/joint_trajectory_command_broadcaster_right/joint_trajectory',
            '--controller-ros-args',
            '-r /hand_l_controller/joint_trajectory:='
            '/leader/joint_trajectory_command_broadcaster_left_hand/joint_trajectory',
            '--controller-ros-args',
            '-r /hand_r_controller/joint_trajectory:='
            '/leader/joint_trajectory_command_broadcaster_right_hand/joint_trajectory',
            '--controller-ros-args',
            '-r /head_controller/joint_trajectory:='
            '/leader/joystick_controller_left/joint_trajectory',
            '--controller-ros-args',
            '-r /lift_controller/joint_trajectory:='
            '/leader/joystick_controller_right/joint_trajectory',
            'arm_l_controller',
            'arm_r_controller',
            'head_controller',
            'lift_controller',
            'hand_l_controller',
            'hand_r_controller',
            'effort_l_controller',
            'effort_r_controller',
            'pressure_l_broadcaster',
            'pressure_r_broadcaster',
        ],
        parameters=[robot_description],
    )

    delay_rviz_after_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rviz_node]
        )
    )

    left_current_command_process = ExecuteProcess(
        name='current_command_process',
        cmd=[
            'ros2', 'topic', 'pub',
            '-r', '50',
            '-t', '50',
            '-p', '50',
            '/effort_l_controller/commands',
            'std_msgs/msg/Float64MultiArray',
            'data: [300.0, 300.0, 300.0, 300.0,'
                    '300.0, 300.0, 300.0, 300.0,'
                    '300.0, 300.0, 300.0, 300.0,'
                    '300.0, 300.0, 300.0, 300.0,'
                    '300.0, 300.0, 300.0, 300.0]',
        ],
    )

    right_current_command_process = ExecuteProcess(
        name='current_command_process',
        cmd=[
            'ros2', 'topic', 'pub',
            '-r', '50',
            '-t', '50',
            '-p', '50',
            '/effort_r_controller/commands',
            'std_msgs/msg/Float64MultiArray',
            'data: [300.0, 300.0, 300.0, 300.0,'
                    '300.0, 300.0, 300.0, 300.0,'
                    '300.0, 300.0, 300.0, 300.0,'
                    '300.0, 300.0, 300.0, 300.0,'
                    '300.0, 300.0, 300.0, 300.0]',
        ],
    )

    delay_left_hand_current_command_process_after_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=robot_controller_spawner,
            on_exit=[left_current_command_process],
        )
    )

    delay_right_hand_current_command_process_after_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=robot_controller_spawner,
            on_exit=[right_current_command_process],
        )
    )

    trajectory_params_file = PathJoinSubstitution([
        FindPackageShare('ffw_bringup'),
        'config',
        model,
        init_position_file,
    ])

    joint_trajectory_executor_left = Node(
        package='ffw_bringup',
        executable='joint_trajectory_executor',
        name='arm_l_joint_trajectory_executor',
        parameters=[trajectory_params_file],
        output='screen',
    )
    joint_trajectory_executor_right = Node(
        package='ffw_bringup',
        executable='joint_trajectory_executor',
        name='arm_r_joint_trajectory_executor',
        parameters=[trajectory_params_file],
        output='screen',
    )
    joint_trajectory_executor_head = Node(
        package='ffw_bringup',
        executable='joint_trajectory_executor',
        name='head_joint_trajectory_executor',
        parameters=[trajectory_params_file],
        output='screen',
    )
    joint_trajectory_executor_lift = Node(
        package='ffw_bringup',
        executable='joint_trajectory_executor',
        name='lift_joint_trajectory_executor',
        parameters=[trajectory_params_file],
        output='screen',
    )
    joint_trajectory_executor_left_hand = Node(
        package='ffw_bringup',
        executable='joint_trajectory_executor',
        name='hand_l_joint_trajectory_executor',
        parameters=[trajectory_params_file],
        output='screen',
    )
    joint_trajectory_executor_right_hand = Node(
        package='ffw_bringup',
        executable='joint_trajectory_executor',
        name='hand_r_joint_trajectory_executor',
        parameters=[trajectory_params_file],
        output='screen',
    )

    init_position_event_handler = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=robot_controller_spawner,
            on_exit=[
                joint_trajectory_executor_left,
                joint_trajectory_executor_right,
                joint_trajectory_executor_head,
                joint_trajectory_executor_lift,
                joint_trajectory_executor_left_hand,
                joint_trajectory_executor_right_hand,
            ]
        ),
        condition=IfCondition(init_position)
    )

    bringup_launch_dir = PathJoinSubstitution([FindPackageShare('ffw_bringup'), 'launch'])
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([bringup_launch_dir,
                                                            'camera.launch.py'])),
        launch_arguments={
            'head_camera_type': head_camera_type,
            'camera_profile': LaunchConfiguration('camera_profile'),
            'auto_assign_cameras': auto_assign_cameras,
        }.items(),
        condition=IfCondition(launch_cameras)
    )

    camera_timer_20s = TimerAction(period=20.0, actions=[camera_launch],
                                   condition=IfCondition(init_position))
    camera_timer_10s = TimerAction(period=10.0, actions=[camera_launch],
                                   condition=UnlessCondition(init_position))

    head_eef_tracker_node = Node(
        package='ffw_bringup',
        executable='head_eef_tracker',
        name='head_eef_tracker',
        output='screen',
        parameters=[{
            'eef_l_link': 'hx5_d20_left_base',
            'eef_r_link': 'hx5_d20_right_base',
        }],
        condition=IfCondition(use_head_eef_tracker),
    )

    # The follower owns the shared teleoperation and external-control runtime.
    config_dir = PathJoinSubstitution([FindPackageShare('ffw_bringup'), 'config'])
    # Follower-only configuration; leader inputs use the common topic contract.
    teleoperation_configs = [
        PathJoinSubstitution([config_dir, model, 'ffw_bh5_teleoperation.yaml']),
    ]
    teleoperation_node = Node(
        package='cyclo_teleoperation',
        executable='cyclo_teleoperation_node',
        name='cyclo_teleoperation',
        parameters=[ParameterFile(path, allow_substs=True) for path in teleoperation_configs] + [{
            'use_sim_time': ParameterValue(use_sim, value_type=bool),
        }],
        output='screen',
    )

    # Start after every initial motion; without initial motion, wait for controllers.
    initialization_processes = [
        joint_trajectory_executor_left, joint_trajectory_executor_right,
        joint_trajectory_executor_head, joint_trajectory_executor_lift,
        joint_trajectory_executor_left_hand, joint_trajectory_executor_right_hand,
    ]
    after_initialization = start_after_success(initialization_processes, teleoperation_node)
    teleoperation_start_handlers = [
        RegisterEventHandler(
            OnProcessExit(target_action=process, on_exit=after_initialization),
            condition=IfCondition(init_position),
        ) for process in initialization_processes
    ]
    teleoperation_start_handlers.append(RegisterEventHandler(OnProcessExit(
        target_action=robot_controller_spawner,
        on_exit=start_after_success([robot_controller_spawner], teleoperation_node)),
        condition=UnlessCondition(init_position)))

    return LaunchDescription(
        declared_arguments + [
            OpaqueFunction(function=resolve_hand_models),
            *teleoperation_start_handlers,
            control_node,
            robot_state_pub_node,
            joint_state_broadcaster_spawner,
            delay_rviz_after_joint_state_broadcaster_spawner,
            robot_controller_spawner,
            delay_left_hand_current_command_process_after_controllers,
            delay_right_hand_current_command_process_after_controllers,
            init_position_event_handler,
            camera_timer_20s,
            camera_timer_10s,
            head_eef_tracker_node,
        ]
    )

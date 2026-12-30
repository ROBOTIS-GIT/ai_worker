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
# Authors: Dongyun Kim


import os
import sys

from ffw_bringup import w2_startup
from ffw_bringup.launch_utils import (
    managed_controllers, robot_manager_preflight, start_after_success,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.conditions import UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch.substitutions import FindExecutable
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    guarded = (os.getenv('AI_WORKER_DHI2') == 'true' and
               os.getenv('AI_WORKER_DHI2_W2') == 'true')
    declared_arguments = [
        DeclareLaunchArgument(
            'cyclo_status', default_value='false', choices=['true', 'false'],
            description='Publish W2 state through the shared Cyclo broadcaster.'),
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
        DeclareLaunchArgument('head_camera_type', default_value='realsense',
                              choices=['zed', 'realsense'],
                              description='Head camera type. realsense for w2 (D455 head), '
                                          'zed for sg2/bg2/sh5/bh5.'),
        DeclareLaunchArgument('camera_profile', default_value='default',
                              choices=['default', 'data_factory'],
                              description='Camera settings for normal use or Data Factory.'),
        DeclareLaunchArgument('auto_assign_cameras', default_value='true',
                              choices=['true', 'false'],
                              description='Use automatic assignment or the manual camera YAML.'),
        DeclareLaunchArgument('launch_lidar', default_value='true',
                              description='Whether to launch lidar.'),
        DeclareLaunchArgument('init_position', default_value='false' if guarded else 'true',
                              description='Whether to launch the init_position node.'),
        DeclareLaunchArgument('model', default_value='w2_follower',
                              description='Robot model name.'),
        DeclareLaunchArgument('use_head_eef_tracker', default_value='false',
                              description='Whether to launch the head EEF tracker node.'),
        DeclareLaunchArgument(
            'init_position_file',
            default_value='w2_follower_initial_positions.yaml',
            description='Initial position file.'),
        DeclareLaunchArgument(
            'ros2_control_type',
            default_value='w2_follower',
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
    launch_lidar = LaunchConfiguration('launch_lidar')
    init_position = LaunchConfiguration('init_position')
    model = LaunchConfiguration('model')
    use_head_eef_tracker = LaunchConfiguration('use_head_eef_tracker')
    init_position_file = LaunchConfiguration('init_position_file')
    ros2_control_type = LaunchConfiguration('ros2_control_type')

    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ',
        PathJoinSubstitution([FindPackageShare('ffw_description'),
                              'urdf',
                              model,
                              'w2_follower.urdf.xacro']),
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
        'init_position_file:=', init_position_file,
        ' ',
        'ros2_control_type:=', ros2_control_type,
    ])

    controller_manager_config = PathJoinSubstitution([
        FindPackageShare('ffw_bringup'), 'config', model,
        'w2_follower_ai_hardware_controller.yaml'
    ])
    rviz_config_file = PathJoinSubstitution([
        FindPackageShare('ffw_description'), 'rviz', 'w2.rviz'
    ])

    description = ParameterValue(robot_description_content, value_type=str)
    robot_description = {'robot_description': description}

    control_parameters = [robot_description, controller_manager_config]
    if guarded:
        control_parameters.append({
            'hardware_components_initial_state.unconfigured': list(w2_startup.COMPONENTS)
        })

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=control_parameters,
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
            '-r /head_controller/joint_trajectory:='
            '/leader/joystick_controller_left/joint_trajectory',
            '--controller-ros-args',
            '-r /lift_controller/joint_trajectory:='
            '/leader/joystick_controller_right/joint_trajectory',
            *managed_controllers([
                'arm_l_controller',
                'arm_r_controller',
                'head_controller',
                'lift_controller',
            ]),
        ],
        parameters=[robot_description],
    )

    # Separate spawner for swerve_steering_initial_position_controller
    swerve_steering_initial_position_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['swerve_steering_initial_position_controller'],
        parameters=[robot_description],
        condition=IfCondition(init_position),
    )

    # Unspawner for swerve_steering_initial_position_controller
    swerve_steering_initial_position_unspawner = Node(
        package='controller_manager',
        executable='unspawner',
        arguments=['swerve_steering_initial_position_controller'],
        output='screen',
    )

    # Spawner for swerve_drive_controller
    swerve_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['swerve_drive_controller'],
        parameters=[robot_description],
        output='screen',
    )

    # Direct spawner for swerve_drive_controller when init_position is false
    swerve_drive_spawner_direct = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['swerve_drive_controller'],
        parameters=[robot_description],
        output='screen',
        condition=UnlessCondition(init_position),
    )

    # Add a TimerAction to delay swerve_drive_spawner by 5 seconds after unspawning
    swerve_drive_spawner_delayed = TimerAction(
        period=5.0,
        actions=[swerve_drive_spawner],
    )

    delay_rviz_after_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rviz_node]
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
    joint_trajectory_executor_swerve_steering = Node(
        package='ffw_bringup',
        executable='joint_trajectory_executor',
        name='swerve_steering_joint_trajectory_executor',
        parameters=[trajectory_params_file],
        output='screen',
        condition=IfCondition(init_position),
    )

    init_position_event_handler = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=robot_controller_spawner,
            on_exit=[
                joint_trajectory_executor_left,
                joint_trajectory_executor_right,
                joint_trajectory_executor_head,
                joint_trajectory_executor_lift,
                joint_trajectory_executor_swerve_steering
            ]
        ),
        condition=IfCondition(init_position)
    )

    # Event handler to unspawn swerve_steering_initial_position_controller and
    # spawn swerve_drive_controller
    # when joint_trajectory_executor_swerve_steering is done
    swerve_controller_switch_event_handler = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_trajectory_executor_swerve_steering,
            on_exit=[
                swerve_steering_initial_position_unspawner,
                swerve_drive_spawner_delayed
            ]
        ),
        condition=IfCondition(init_position)
    )

    # Camera launch include — w2 default is realsense head camera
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

    # Camera timers with conditional delay based on init_position
    camera_timer_20s = TimerAction(period=20.0, actions=[camera_launch],
                                   condition=IfCondition(init_position))
    camera_timer_10s = TimerAction(period=10.0, actions=[camera_launch],
                                   condition=UnlessCondition(init_position))

    # Lidar launch include
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([bringup_launch_dir,
                                                            'lidar_dual.launch.py'])),
        condition=IfCondition(launch_lidar)
    )

    # Lidar timers with conditional delay based on init_position
    lidar_timer_20s = TimerAction(period=20.0, actions=[lidar_launch],
                                  condition=IfCondition(init_position))
    lidar_timer_10s = TimerAction(period=10.0, actions=[lidar_launch],
                                  condition=UnlessCondition(init_position))

    # Head EEF Tracker node
    head_eef_tracker_node = Node(
        package='ffw_bringup',
        executable='head_eef_tracker',
        name='head_eef_tracker',
        output='screen',
        condition=IfCondition(use_head_eef_tracker),
    )

    dual_laser_merger_node = Node(
        package='dual_laser_merger',
        executable='dual_laser_merger_node',
        output='screen',
        parameters=[{
            'laser_1_topic': '/scan_left',
            'laser_2_topic': '/scan_right',
            'merged_scan_topic': '/scan',
            'merged_cloud_topic': '/scan_cloud',
            'target_frame': 'base_link',
            'angle_min': -3.141592654,
            'angle_max': 3.141592654,
            'angle_increment': 0.006544985,
            'scan_time': 0.1,
            'range_min': 0.05,
            'range_max': 20.0,
            'use_inf': True,
            'tolerance': 0.05,
            'queue_size': 10,
            'enable_shadow_filter': True,
            'enable_average_filter': True,
        }, {
            'use_sim_time': use_sim,
        }],
    )

    # The follower owns the shared teleoperation and external-control runtime.
    config_dir = PathJoinSubstitution([FindPackageShare('ffw_bringup'), 'config'])
    # Follower-only configuration; leader inputs use the common topic contract.
    teleoperation_configs = [
        PathJoinSubstitution([config_dir, model, 'w2_teleoperation.yaml']),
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
        swerve_drive_spawner,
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

    def prepare_status(context):
        if not guarded or IfCondition(use_sim).evaluate(context) or IfCondition(
                use_mock_hardware).evaluate(context):
            raise RuntimeError('Cyclo Status requires guarded W2 DHI 2 hardware')
        from ffw_bringup.w2_status import broadcaster
        status = broadcaster(description.evaluate(context), 'w2_follower')
        return [RegisterEventHandler(OnProcessExit(
            target_action=robot_controller_spawner,
            on_exit=start_after_success([robot_controller_spawner], status)))]

    declared_arguments.append(OpaqueFunction(
        function=prepare_status, condition=IfCondition(LaunchConfiguration('cyclo_status'))))

    if guarded:
        gate = ExecuteProcess(
            cmd=[sys.executable, '-m', 'ffw_bringup.w2_startup', 'activate'],
            output='screen')
        after_hardware = [
            joint_state_broadcaster_spawner,
            robot_controller_spawner,
            swerve_steering_initial_position_spawner,
            swerve_drive_spawner_direct,
            camera_timer_20s,
            camera_timer_10s,
            lidar_timer_20s,
            lidar_timer_10s,
            head_eef_tracker_node,
            dual_laser_merger_node,
        ]

        def begin(context):
            return after_hardware if IfCondition(use_sim).evaluate(context) else [gate]

        def on_gate_exit(event, context):
            if context.is_shutdown:
                return []
            if event.returncode != 0:
                raise RuntimeError('W2 hardware startup failed. No controllers will be spawned.')
            return after_hardware

        def check_process(event, context):
            if not context.is_shutdown and (event.action == control_node or event.returncode):
                raise RuntimeError('W2 control process exited unexpectedly. Stopping launch.')
            return []

        watched = [control_node, joint_state_broadcaster_spawner, robot_controller_spawner,
                   swerve_drive_spawner_direct, swerve_steering_initial_position_spawner,
                   swerve_drive_spawner]
        return LaunchDescription(declared_arguments + [
            robot_manager_preflight(controller_manager_config, UnlessCondition(use_sim)),
            OpaqueFunction(function=w2_startup.preflight, condition=UnlessCondition(use_sim)),
            *[RegisterEventHandler(OnProcessExit(target_action=proc, on_exit=check_process))
              for proc in watched],
            *teleoperation_start_handlers,
            init_position_event_handler,
            swerve_controller_switch_event_handler,
            delay_rviz_after_joint_state_broadcaster_spawner,
            RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=on_gate_exit)),
            control_node,
            robot_state_pub_node,
            OpaqueFunction(function=begin),
        ])

    return LaunchDescription(
        declared_arguments + [
            robot_manager_preflight(controller_manager_config, UnlessCondition(use_sim)),
            *teleoperation_start_handlers,
            control_node,
            robot_state_pub_node,
            joint_state_broadcaster_spawner,
            delay_rviz_after_joint_state_broadcaster_spawner,
            robot_controller_spawner,
            swerve_steering_initial_position_spawner,
            swerve_drive_spawner_direct,
            init_position_event_handler,
            swerve_controller_switch_event_handler,
            camera_timer_20s,
            camera_timer_10s,
            lidar_timer_20s,
            lidar_timer_10s,
            head_eef_tracker_node,
            dual_laser_merger_node,
        ]
    )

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
# Authors: Dongyun Kim, Hyunwoo Nam

import os
import sys

from ffw_bringup import w2_startup
from launch import LaunchDescription
from launch.actions import EmitEvent
from launch.events import Shutdown
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction
from launch.actions import IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.actions import RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare

from ffw_bringup.launch_utils import managed_controllers, validate_robot_manager_config


def generate_launch_description():
    return LaunchDescription([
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
                              description='Whether to launch head and hand cameras.'),
        DeclareLaunchArgument('head_camera_type', default_value='realsense',
                              choices=['zed', 'realsense'],
                              description='Head camera type.'),
        DeclareLaunchArgument('camera_profile', default_value='default',
                              choices=['default', 'data_factory'],
                              description='Camera settings for normal use or Data Factory.'),
        DeclareLaunchArgument('auto_assign_cameras', default_value='true',
                              choices=['true', 'false'],
                              description='Use automatic assignment or the manual camera YAML.'),
        DeclareLaunchArgument('launch_lidar', default_value='true',
                              description='Whether to launch lidar.'),
        DeclareLaunchArgument('init_position', default_value='true',
                              description='Move to the initial joint positions.'),
        DeclareLaunchArgument('hand', default_value='hx5_d20_rev3',
                              choices=['hx5_d20_rev2', 'hx5_d20_rev3'],
                              description='Default HX5 revision for both hands.'),
        DeclareLaunchArgument('hand_left', default_value=LaunchConfiguration('hand'),
                              choices=['hx5_d20_rev2', 'hx5_d20_rev3'],
                              description='Left hand model.'),
        DeclareLaunchArgument('hand_right', default_value=LaunchConfiguration('hand'),
                              choices=['hx5_d20_rev2', 'hx5_d20_rev3'],
                              description='Right hand model.'),
        DeclareLaunchArgument('model', default_value='w2_hx5_follower',
                              description='Robot model name.'),
        DeclareLaunchArgument('use_head_eef_tracker', default_value='false',
                              description='Whether to launch the head EEF tracker node.'),
        DeclareLaunchArgument(
            'init_position_file',
            default_value='w2_hx5_follower_initial_positions.yaml',
            description='Initial position file.'),
        DeclareLaunchArgument(
            'ros2_control_type',
            default_value='w2_hx5_follower',
            choices=['w2_hx5_follower', 'w2_hx5_follower_smooth'],
            description='Follower actuator profile.',
        ),
        DeclareLaunchArgument(
            'cyclo_status', default_value='false', choices=['true', 'false'],
            description='Publish read-only W2 HX5 state with the shared Cyclo broadcaster.'),
        OpaqueFunction(function=launch_setup),
    ])


def hand_current_commands():
    """Set the BH5/SH5 initial current for each of the 20 joints per hand."""
    return [
        ExecuteProcess(
            name=f'hand_{side}_current_command',
            cmd=[
                'ros2', 'topic', 'pub', '-r', '50', '-t', '50', '-p', '50',
                f'/effort_{side}_controller/commands',
                'std_msgs/msg/Float64MultiArray', f'data: {[300.0] * 20}',
            ],
        )
        for side in ('l', 'r')
    ]


def home_group(group, positions):
    return Node(
        package='ffw_bringup', executable='joint_trajectory_executor',
        name=f'{group}_joint_trajectory_executor', parameters=[positions], output='screen',
    )


def after_success(processes, action):
    """Start the action once every prerequisite has finished successfully."""
    pending = set(processes)

    def on_exit(event, context):
        if event.action not in pending:
            return []
        if event.returncode != 0:
            pending.clear()
            return [LogInfo(msg='Initialization failed. Skipping the dependent action.')]
        pending.remove(event.action)
        return [] if pending else [action]

    return [
        RegisterEventHandler(OnProcessExit(target_action=process, on_exit=on_exit))
        for process in processes
    ]


def launch_setup(context):
    model = LaunchConfiguration('model')
    simulated = IfCondition(LaunchConfiguration('use_sim')).evaluate(context)
    initialize = IfCondition(LaunchConfiguration('init_position')).evaluate(context)
    hand_left = LaunchConfiguration('hand_left')
    hand_right = LaunchConfiguration('hand_right')
    description = FindPackageShare('ffw_description')
    bringup = FindPackageShare('ffw_bringup')
    config = PathJoinSubstitution([bringup, 'config', model])
    controller_config = PathJoinSubstitution([config, 'w2_hx5_follower_ai_hardware_controller.yaml'])
    if not simulated:
        validate_robot_manager_config(controller_config.perform(context))
    mock = IfCondition(LaunchConfiguration('use_mock_hardware')).evaluate(context)
    dhi2 = os.getenv('AI_WORKER_DHI2', '').lower() in ('true', '1')
    guarded = dhi2 and not simulated and not mock
    publish = IfCondition(LaunchConfiguration('cyclo_status')).evaluate(context)
    status = None
    if publish:
        if simulated or mock or not dhi2:
            raise RuntimeError('W2 HX5 Cyclo Status requires DHI 2 hardware state interfaces')
        if any(hand.perform(context) != 'hx5_d20_rev3' for hand in (hand_left, hand_right)):
            raise RuntimeError('The W2 HX5 diagnostics profile requires two HX5 D20 Rev3 hands')
    xacro = Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([description, 'urdf', model, 'w2_hx5_follower.urdf.xacro']),
        ' model:=', model,
        ' hand_left:=', hand_left,
        ' hand_right:=', hand_right,
        ' port_name:=', LaunchConfiguration('port_name'),
        ' use_sim:=', LaunchConfiguration('use_sim'),
        ' use_mock_hardware:=', LaunchConfiguration('use_mock_hardware'),
        ' mock_sensor_commands:=', LaunchConfiguration('mock_sensor_commands'),
        ' ros2_control_type:=', LaunchConfiguration('ros2_control_type'),
    ])
    if publish:
        from ffw_bringup.w2_status import broadcaster
        xacro = xacro.perform(context)
        status = broadcaster(xacro, 'w2_hx5_follower')
    if guarded:
        w2_startup.preflight(context)
    if (not simulated and not mock and
            os.getenv('AI_WORKER_W2_HX5_PREFLIGHT', '').lower() in ('true', '1')):
        if any(hand.perform(context) != 'hx5_d20_rev3' for hand in (hand_left, hand_right)):
            raise RuntimeError('The site preflight requires two HX5 D20 Rev3 hands')
        from ffw_bringup.w2_hx5_preflight import preflight
        port_lock = preflight(LaunchConfiguration('port_name').perform(context))
        context.extend_globals({'w2_hx5_port_lock': port_lock})
    positions = PathJoinSubstitution([config, LaunchConfiguration('init_position_file')])

    robot_description = {'robot_description': ParameterValue(xacro, value_type=str)}
    actions = [
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[robot_description, {'use_sim_time': simulated}], output='screen',
        ),
    ]
    if not simulated:
        common_config = PathJoinSubstitution([bringup, 'config', 'common'])
        actions.append(Node(
            package='controller_manager', executable='ros2_control_node', output='both',
            parameters=[
                robot_description,
                controller_config,
                PathJoinSubstitution([common_config, [hand_left, '_left_controllers.yaml']]),
                PathJoinSubstitution([common_config, [hand_right, '_right_controllers.yaml']]),
                *([{'hardware_components_initial_state.unconfigured':
                    list(w2_startup.HX5_COMPONENTS)}] if guarded else []),
            ],
        ))

    joint_states = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster'], output='screen',
    )
    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', PathJoinSubstitution([description, 'rviz', 'w2_hx5.rviz'])],
        parameters=[{'use_sim_time': simulated}],
        condition=IfCondition(LaunchConfiguration('start_rviz')),
    )
    steering = 'swerve_steering_initial_position_controller'
    drive = 'swerve_drive_controller'
    controller_names = [
        'arm_l_controller', 'arm_r_controller', 'head_controller', 'lift_controller',
        'hand_l_controller', 'hand_r_controller', 'effort_l_controller', 'effort_r_controller',
        steering if initialize else drive,
    ]
    if not simulated:
        controller_names = managed_controllers([
            *controller_names, 'pressure_l_broadcaster', 'pressure_r_broadcaster',
        ])

    controllers = Node(
        package='controller_manager', executable='spawner', output='screen',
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
            '--controller-ros-args',
            '-r /hand_l_controller/joint_trajectory:='
            '/leader/joint_trajectory_command_broadcaster_left_hand/joint_trajectory',
            '--controller-ros-args',
            '-r /hand_r_controller/joint_trajectory:='
            '/leader/joint_trajectory_command_broadcaster_right_hand/joint_trajectory',
            *controller_names,
        ],
    )
    actions.extend(after_success([joint_states], rviz))
    actions.extend(after_success([joint_states], controllers))
    startup = [] if simulated else hand_current_commands()
    ready = [controllers]
    if initialize:
        groups = ('arm_l', 'arm_r', 'head', 'lift', 'hand_l', 'hand_r')
        ready = [home_group(group, positions) for group in groups]
        startup.extend(ready)

        # Switch the steering joints to the drive controller after homing.
        home_steering = home_group('swerve_steering', positions)
        release_steering = Node(
            package='controller_manager', executable='unspawner', arguments=[steering],
            output='screen',
        )
        start_drive = Node(
            package='controller_manager', executable='spawner', arguments=[drive],
            output='screen',
        )
        startup.append(home_steering)
        actions.extend(after_success([home_steering], release_steering))
        actions.extend(after_success(
            [release_steering], TimerAction(period=5.0, actions=[start_drive])))
        ready.append(start_drive)

    if startup:
        actions.extend(after_success([controllers], GroupAction(actions=startup)))
    teleop_config = PathJoinSubstitution([config, 'w2_hx5_teleoperation.yaml'])
    teleoperation = Node(
        package='cyclo_teleoperation', executable='cyclo_teleoperation_node',
        name='cyclo_teleoperation', output='screen',
        parameters=[ParameterFile(teleop_config, allow_substs=True), {'use_sim_time': simulated}],
    )
    actions.extend(after_success(ready, teleoperation))
    if status is not None:
        # A diagnostic spawner failure must never trigger homing or hold up controller startup.
        actions.extend(after_success([controllers], status))
    if guarded:
        activate = ExecuteProcess(
            cmd=[sys.executable, '-m', 'ffw_bringup.w2_startup', 'activate-hx5'],
            output='screen',
        )

        def activated(event, _context):
            if event.returncode != 0:
                return [EmitEvent(event=Shutdown(
                    reason='W2 HX5 hardware activation failed. Controllers were not started.'))]
            return [joint_states]

        actions.extend([
            RegisterEventHandler(OnProcessExit(target_action=activate, on_exit=activated)),
            activate,
        ])
    else:
        actions.append(joint_states)

    delay = 20.0 if initialize else 10.0
    if not simulated and IfCondition(LaunchConfiguration('launch_cameras')).evaluate(context):
        cameras = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                bringup, 'launch', 'camera.launch.py',
            ])),
            launch_arguments={
                'head_camera_type': LaunchConfiguration('head_camera_type'),
                'camera_profile': LaunchConfiguration('camera_profile'),
                'auto_assign_cameras': LaunchConfiguration('auto_assign_cameras'),
            }.items(),
        )
        actions.append(TimerAction(period=delay, actions=[cameras]))
    actions.append(Node(
        package='ffw_bringup', executable='head_eef_tracker', output='screen',
        parameters=[{
            'eef_l_link': 'hx5_d20_left_base',
            'eef_r_link': 'hx5_d20_right_base',
        }],
        condition=IfCondition(LaunchConfiguration('use_head_eef_tracker')),
    ))

    launch_lidar = IfCondition(LaunchConfiguration('launch_lidar')).evaluate(context)
    if launch_lidar:
        lidar = IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup, 'launch', 'lidar_dual.launch.py'])))
        actions.append(TimerAction(period=delay, actions=[lidar]))
    if simulated or launch_lidar:
        actions.append(Node(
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
                'use_sim_time': simulated,
            }],
        ))
    return actions

#!/usr/bin/env python3
"""Launch an AUBO arm on a 3-DOF wave platform in Gazebo Harmonic.

用法:
    ros2 launch aubo_sim aubo_gazebo.launch.py                      # 静平台
    ros2 launch aubo_sim aubo_gazebo.launch.py wave:=true           # 平台晃
    ros2 launch aubo_sim aubo_gazebo.launch.py wave:=true compensate:=true
        # 末端保持不动：启动补偿控制器（arm_controller 替代 joint_trajectory_controller）
    ros2 launch aubo_sim aubo_gazebo.launch.py wave:=true compensate:=true \
        sensor_delay_ms:=30 cmd_delay_ms:=10
    ros2 launch aubo_sim aubo_gazebo.launch.py model:=i12 | rviz:=true | headless:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('aubo_sim')
    world = os.path.join(pkg, 'world', 'aubo.world')
    rviz_file = os.path.join(pkg, 'rviz', 'aubo.rviz')

    model = LaunchConfiguration('model')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('rviz')
    use_wave = LaunchConfiguration('wave')
    compensate = LaunchConfiguration('compensate')

    xacro_cmd = Command(['xacro ', os.path.join(pkg, 'urdf', 'aubo_'), model, '.urdf.xacro'])

    robot_description = {
        'robot_description': ParameterValue(xacro_cmd, value_type=str)
    }

    share_parent = os.path.dirname(pkg)
    gz_resource_path = share_parent + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', '')

    gz_launch = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')

    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': ['-r -v 3 ', world]}.items(),
        condition=UnlessCondition(headless),
    )
    gz_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': ['-s -r -v 3 ', world]}.items(),
        condition=IfCondition(headless),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': True}],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description',
                   '-name', ['aubo_', model],
                   '-z', '0.0'],
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   '/base/imu@sensor_msgs/msg/Imu[gz.msgs.IMU'],
    )

    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=['joint_state_broadcaster',
                   '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '120'],
    )

    jtc_spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        condition=UnlessCondition(compensate),
        arguments=['joint_trajectory_controller',
                   '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '120'],
    )

    arm_spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        condition=IfCondition(compensate),
        arguments=['arm_controller',
                   '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '120'],
    )

    platform_spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=['platform_controller',
                   '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '120'],
    )

    wave_node = Node(
        package='aubo_sim',
        executable='wave_base',
        output='screen',
        condition=IfCondition(use_wave),
        parameters=[{
            'use_sim_time': True,
            'wave_mode': LaunchConfiguration('wave_mode'),
            'seed': ParameterValue(LaunchConfiguration('wave_seed'), value_type=int),
            'heave': ParameterValue(LaunchConfiguration('heave'), value_type=float),
            'roll': ParameterValue(LaunchConfiguration('roll'), value_type=float),
            'pitch': ParameterValue(LaunchConfiguration('pitch'), value_type=float),
            'period': ParameterValue(LaunchConfiguration('period'), value_type=float),
            'rate': ParameterValue(LaunchConfiguration('rate'), value_type=float),
            'ramp_sec': 0.0,
            'wait_for_compensator': False,
        }],
    )

    compensator = Node(
        package='aubo_sim',
        executable='base_compensator',
        output='screen',
        additional_env={'OPENBLAS_NUM_THREADS': '1'},
        condition=IfCondition(compensate),
        parameters=[{
            'enable': True,
            'use_sim_time': True,
            'state_source': LaunchConfiguration('state_source'),
            'sensor_delay_ms': ParameterValue(LaunchConfiguration('sensor_delay_ms'), value_type=float),
            'cmd_delay_ms': ParameterValue(LaunchConfiguration('cmd_delay_ms'), value_type=float),
            'hold_sec': ParameterValue(LaunchConfiguration('hold_sec'), value_type=float),
            'settle_sec': ParameterValue(LaunchConfiguration('settle_sec'), value_type=float),
            'engage_sec': ParameterValue(LaunchConfiguration('engage_sec'), value_type=float),
            'use_prediction': ParameterValue(LaunchConfiguration('use_prediction'), value_type=bool),
            'predict_horizon_ms': ParameterValue(LaunchConfiguration('predict_horizon_ms'), value_type=float),
            'predict_method': LaunchConfiguration('predict_method'),
            'residual_model_path': LaunchConfiguration('residual_model_path'),
            'control_method': LaunchConfiguration('control_method'),
            'mpc_steps': ParameterValue(LaunchConfiguration('mpc_steps'), value_type=int),
            'mpc_step_sec': ParameterValue(LaunchConfiguration('mpc_step_sec'), value_type=float),
            'mpc_acceleration': ParameterValue(LaunchConfiguration('mpc_acceleration'), value_type=float),
        }],
    )

    estimator = Node(
        package='aubo_sim', executable='base_state_estimator', output='screen',
        condition=IfCondition(compensate),
        parameters=[{'use_sim_time': True,
                     'sensor_delay_ms': ParameterValue(LaunchConfiguration('sensor_delay_ms'), value_type=float)}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_file],
        parameters=[robot_description, {'use_sim_time': True}],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('state_source', default_value='imu', description='imu fusion or truth baseline'),
        DeclareLaunchArgument('control_method', default_value='jacobian', description='jacobian / mpc'),
        DeclareLaunchArgument('mpc_steps', default_value='10'),
        DeclareLaunchArgument('mpc_step_sec', default_value='0.02'),
        DeclareLaunchArgument('mpc_acceleration', default_value='10.0', description='Joint acceleration limit rad/s^2'),
        DeclareLaunchArgument('wave_mode', default_value='irregular'),
        DeclareLaunchArgument('wave_seed', default_value='7'),
        DeclareLaunchArgument('model', default_value='i16'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('wave', default_value='false'),
        DeclareLaunchArgument('compensate', default_value='false'),
        DeclareLaunchArgument('sensor_delay_ms', default_value='0.0',
                              description='底座位姿延迟 (ms)'),
        DeclareLaunchArgument('cmd_delay_ms', default_value='0.0',
                              description='关节指令延迟 (ms)'),
        DeclareLaunchArgument('settle_sec', default_value='4.0',
                              description='平滑移动到准备位姿的最短时间 (s)，随后等待稳定'),
        DeclareLaunchArgument('hold_sec', default_value='0.0',
                              description='可选锁臂跟随对照时长 (s)，默认立即接入补偿'),
        DeclareLaunchArgument('engage_sec', default_value='5.0',
                              description='从跟随平台到保持世界目标的平滑过渡时间 (s)'),
        DeclareLaunchArgument('use_prediction', default_value='true',
                              description='true = 用底座位姿预测'),
        DeclareLaunchArgument('predict_horizon_ms', default_value='0.0',
                              description='额外预测提前量 (ms)，测量年龄、命令延迟和控制器调度自动加入'),
        DeclareLaunchArgument('predict_method', default_value='ridge',
                              description='预测方法：ridge / ridge_nn / kalman / poly'),
        DeclareLaunchArgument('residual_model_path',
                              default_value=os.path.join(pkg, 'models', 'residual_mlp.npz')),
        DeclareLaunchArgument('heave', default_value='0.05'),
        DeclareLaunchArgument('roll', default_value='0.03'),
        DeclareLaunchArgument('pitch', default_value='0.02'),
        DeclareLaunchArgument('period', default_value='6.0'),
        DeclareLaunchArgument('rate', default_value='100.0'),

        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', gz_resource_path),

        gz_gui,
        gz_headless,
        robot_state_publisher,
        clock_bridge,
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb_spawner])),
        RegisterEventHandler(OnProcessExit(target_action=jsb_spawner,
                                          on_exit=[jtc_spawner, arm_spawner, platform_spawner])),
        RegisterEventHandler(OnProcessExit(target_action=platform_spawner,on_exit=[wave_node])),
        estimator,
        RegisterEventHandler(OnProcessExit(target_action=arm_spawner,on_exit=[compensator])),
        rviz,
    ])

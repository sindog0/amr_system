import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    EmitEvent
)

from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import(
    LaunchConfiguration,
    Command,
    FindExecutable
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    #1 获取机器人描述包路径
    simulation_share = get_package_share_directory(
        'wheeled_gazebo'
    )

    #2 默认文件路径
    default_model = os.path.join(
        simulation_share,
        'urdf',
        'wheeled_robot.sim.urdf.xacro'
    )

    bridge_config = os.path.join(
        simulation_share,
        'config',
        'bridge.yaml'
    )

    use_ekf = LaunchConfiguration('use_ekf')
    declare_use_ekf = DeclareLaunchArgument(
        'use_ekf',
        default_value='true',
        choices=['true', 'false'],
        description='Fuse wheel odometry and IMU. False uses Gazebo odometry TF.'
    )

    camera_rtsp_args = [
        DeclareLaunchArgument('camera_rtsp', default_value='true'),
        DeclareLaunchArgument('camera_rtsp_address', default_value='127.0.0.1'),
        DeclareLaunchArgument('camera_rtsp_port', default_value='8555'),
    ]
    camera_stream = Node(
        package='wheeled_gazebo',
        executable='camera_rtsp',
        output='screen',
        condition=IfCondition(LaunchConfiguration('camera_rtsp')),
        parameters=[{
            'address': ParameterValue(LaunchConfiguration('camera_rtsp_address'), value_type=str),
            'port': ParameterValue(LaunchConfiguration('camera_rtsp_port'), value_type=int),
        }],
    )

    initial_battery = DeclareLaunchArgument(
        'battery_initial_percentage', default_value='1.0',
        description='Initial simulated battery state of charge, from 0.0 to 1.0.',
    )
    battery = Node(
        package='wheeled_gazebo',
        executable='sim_battery.py',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'initial_percentage': ParameterValue(
                LaunchConfiguration('battery_initial_percentage'), value_type=float
            ),
        }],
    )

    model = LaunchConfiguration('model')
    world_name = LaunchConfiguration('world_name')

    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_yaw = LaunchConfiguration('spawn_yaw')

    #3 声明启动参数
    declare_model = DeclareLaunchArgument(
        'model',
        default_value=default_model,
        description='robot URDF/Xacro file'
    )

    declare_world_name = DeclareLaunchArgument(
        'world_name',
        default_value='',
        description='Gazebo world name. Leave empty to discover the running world.'
    )

    declare_spawn_x = DeclareLaunchArgument(
        'spawn_x',
        default_value='0.0'
    )

    declare_spawn_y = DeclareLaunchArgument(
        'spawn_y',
        default_value='0.0'
    )

    declare_spawn_z = DeclareLaunchArgument(
        'spawn_z',
        default_value='0.02'
    )

    declare_spawn_yaw = DeclareLaunchArgument(
        'spawn_yaw',
        default_value='0.0'
    )




    #4 解析机器人描述
    robot_description = ParameterValue(
        LaunchConfiguration('model_xml', default=Command([FindExecutable(name='xacro'), ' ', model])),
        value_type=str
    )


    #5 启动robot_state_publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }]
        
    )

    #6 启动传感器桥接
    sensor_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='sensor_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_config
        }]
    )


    ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('wheeled_localization'), 'launch', 'ekf.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
        condition=IfCondition(use_ekf),
    )

    gazebo_odometry_tf = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gazebo_odometry_tf_bridge',
        arguments=['/sim/odom_tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
        remappings=[('/sim/odom_tf', '/tf')],
        output='screen',
        condition=UnlessCondition(use_ekf),
    )

    #7 将机器人生成到gazebo
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_robot',
        output='screen',
        arguments=[
            '-world', world_name,
            '-topic', '/robot_description',
            '-name', 'wheeled_robot',
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', spawn_z,
            '-Y', spawn_yaw
        ]
    )

    #8 关节状态广播器
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        name='joint_state_broadcaster_spawner',
        output='screen',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '120'
        ]
    )

    #9 差速驱动控制器
    diff_drive_controller =Node(
        package='controller_manager',
        executable='spawner',
        name='diff_drive_controller_spawner',
        output='screen',
        arguments=[
            'diff_drive_controller',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '120'
        ]
    )

    #10 控制器启动事件

    def after_spawn(event, context):
        if event.returncode == 0:
            print('Robot spawned successfully.')
            return [joint_state_broadcaster]
        return [
            EmitEvent(
                event=Shutdown(
                    reason='Failed to spawn robot.'
                )
            )
        ]

    def after_joint_state(event, context):
        if event.returncode == 0:
            print('Joint state broadcaster activated.')
            return [diff_drive_controller]
        return [
            EmitEvent(
                event=Shutdown(
                    reason='Failed to start joint_state_broadcaster.'
                )
            )
        ]     

    spawn_event = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=after_spawn
        )
    )

    joint_state_event = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=after_joint_state
        )
    )

    return LaunchDescription([
        declare_model,
        declare_world_name,
        declare_use_ekf,
        *camera_rtsp_args,
        initial_battery,
        declare_spawn_x,
        declare_spawn_y,
        declare_spawn_z,
        declare_spawn_yaw,

        robot_state_publisher,

        sensor_bridge,
        camera_stream,
        battery,
        ekf,
        gazebo_odometry_tf,

        spawn_event,
        joint_state_event,

        spawn_robot
    ])

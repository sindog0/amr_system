from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    parameters = {
        'broker_host': str,
        'broker_port': int,
        'robot_id': str,
        'use_sim_time': bool,
        'accept_orders': bool,
    }
    return LaunchDescription([
        DeclareLaunchArgument('broker_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('broker_port', default_value='1883'),
        DeclareLaunchArgument('robot_id', default_value='factory-amr-01'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('accept_orders', default_value='true'),
        Node(
            package='robot_task_executor',
            executable='task_executor',
            condition=IfCondition(LaunchConfiguration('accept_orders')),
            output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
        ),
        Node(
            package='robot_agent',
            executable='mqtt_bridge',
            output='screen',
            parameters=[{
                name: ParameterValue(LaunchConfiguration(name), value_type=value_type)
                for name, value_type in parameters.items()
            }],
        ),
    ])

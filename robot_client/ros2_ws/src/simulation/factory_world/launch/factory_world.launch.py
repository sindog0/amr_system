import os

from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    #1获取功能包路径
    pkg_share = get_package_share_directory('factory_world')

    gazebo_share = get_package_share_directory('ros_gz_sim')

    #2获取工厂世界文件
    world_file = os.path.join(
        pkg_share,
        'worlds',
        'factory_map.sdf'
    )

    #3 声明世界文件参数
    world = LaunchConfiguration('world')

    declare_world = DeclareLaunchArgument(
        'world',
        default_value=world_file,
        description='Gazebo world file'
    )

    world_name = LaunchConfiguration('world_name')
    declare_world_name = DeclareLaunchArgument(
        'world_name', default_value='factory_map',
        description='Name of the SDF world used by the Gazebo clock topic',
    )
    world_clock = ['/world/', world_name, '/clock']

    #4 启动gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_share,
                'launch',
                'gz_sim.launch.py'
            )
        ),

        launch_arguments={
            'gz_args': ['-r -v 4 ', world]
        }.items()
    )

    #5 桥接gazebo 仿真时间
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        output='screen',
        arguments=[
            [*world_clock, '@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
        ],
        remappings=[(world_clock, '/clock')],
    )

    return LaunchDescription([
        declare_world,
        declare_world_name,
        gazebo,
        clock_bridge
    ])

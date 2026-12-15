import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def localization_nodes(context):
    navigation_dir = get_package_share_directory('wheeled_navigation')

    map_file = os.path.join(
            get_package_share_directory('factory_simulation'),
            'maps',
            'factory_map.yaml'
        )

    config_dir = os.path.join(navigation_dir, 'config')
    if LaunchConfiguration('robot_model').perform(context) == 'wheeled_gen3':
        config_dir = os.path.join(config_dir, 'wheeled_gen3')
    amcl_config = os.path.join(config_dir, 'amcl.yaml')

    rviz_config = os.path.join(
        navigation_dir, 'rviz', 'navigation.rviz'
    )


    #地图服务器
    map_server = Node(
        package= 'nav2_map_server',
        executable= 'map_server',
        name = 'map_server',
        output = 'screen',
        parameters=[{
            'use_sim_time': True,
            'yaml_filename': map_file 
        }]
    )

    #AMCL定位节点
    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output = 'screen',
        parameters=[amcl_config]
    )

    #生命周期管理器
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='nav2_lifecycle_manager',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names':['map_server','amcl']
        }]
    )

   

    #启动rviz2 -d表示让rviz2加载指定的配置文件
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output ='screen',
        arguments=['-d',rviz_config],
        parameters=[{'use_sim_time': True}]
    )

    stationary_localization = Node(
        package='wheeled_navigation',
        executable='stationary_localization',
        output='screen',
        condition=IfCondition(LaunchConfiguration('stationary_updates')),
        parameters=[{'use_sim_time': True, 'odom_topic': LaunchConfiguration('odom_topic')}],
    )
    return [
        stationary_localization,
        map_server,
        amcl,
        lifecycle_manager,
        rviz_node
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_model', default_value='wheeled', choices=['wheeled', 'wheeled_gen3']),
        DeclareLaunchArgument('stationary_updates', default_value='false'),
        DeclareLaunchArgument('odom_topic', default_value='/odometry/filtered'),
        OpaqueFunction(function=localization_nodes),
    ])

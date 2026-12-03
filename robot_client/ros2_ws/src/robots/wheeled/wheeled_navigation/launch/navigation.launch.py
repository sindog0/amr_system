import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml
from ament_index_python.packages import get_package_share_directory

def navigation_nodes(context):
    params_file = os.path.join(
        get_package_share_directory('wheeled_navigation'),
        'config',
        'nav2_params.yaml'
    )

    rewrites = {}
    if LaunchConfiguration('exploration').perform(context) == 'true':
        rewrites.update({
            'allow_unknown': 'false',
            'planner_server.ros__parameters.GridBased.tolerance': '0.10',
            'required_movement_radius': '0.12',
            'movement_time_allowance': '20.0',
        })
    profile = LaunchConfiguration('profile_overrides').perform(context)
    if profile:
        with open(profile, encoding='utf-8') as config:
            rewrites.update(yaml.safe_load(config))
    nav_to_pose_bt = LaunchConfiguration('nav_to_pose_bt').perform(context)
    if nav_to_pose_bt:
        rewrites['bt_navigator.ros__parameters.default_nav_to_pose_bt_xml'] = nav_to_pose_bt
    lattice = LaunchConfiguration('lattice_filepath').perform(context)
    if lattice:
        rewrites['planner_server.ros__parameters.GridBased.lattice_filepath'] = lattice
    if rewrites:
        params_file = RewrittenYaml(
            source_file=params_file, root_key=None, param_rewrites=rewrites, convert_types=True,
        )

    cmd_vel_remapping = [('cmd_vel', '/diff_drive_controller/cmd_vel')]
    sim_time = {'use_sim_time': True}
    odom_topic = {'odom_topic': LaunchConfiguration('odom_topic')}
    velocity_params = [params_file, sim_time, {'enable_stamped_cmd_vel': True}]

    #1.全局路径规划
    planner = Node(
        package='nav2_planner',
        executable='planner_server',
        name = 'planner_server',
        output = 'screen',
        parameters=[params_file, sim_time]
    )

    #2.路径跟踪控制
    controller = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[*velocity_params, odom_topic],
        remappings=cmd_vel_remapping
    )

    #3.路径平滑
    smoother = Node(
        package='nav2_smoother',
        executable='smoother_server',
        name='smoother_server',
        output='screen',
        parameters=[params_file, sim_time]
    )

    #4.行为服务器
    behavior = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=velocity_params,
        remappings=cmd_vel_remapping
    )

    #5.行为树导航
    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[params_file, sim_time, odom_topic]
    )

    #6生命周期管理
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names':[
                'planner_server',
                'controller_server',
                'smoother_server',
                'behavior_server',
                'bt_navigator'
            ]
        }]

    )

    return [
        planner,
        controller,
        smoother,
        behavior,
        bt_navigator,
        lifecycle_manager
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('odom_topic', default_value='/odometry/filtered'),
        DeclareLaunchArgument('profile_overrides', default_value=''),
        DeclareLaunchArgument('nav_to_pose_bt', default_value=''),
        DeclareLaunchArgument('lattice_filepath', default_value=''),
        DeclareLaunchArgument('exploration', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=navigation_nodes),
    ])

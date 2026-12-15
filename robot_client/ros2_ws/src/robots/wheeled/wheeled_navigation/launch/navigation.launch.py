import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml
from ament_index_python.packages import get_package_share_directory

def navigation_nodes(context):
    config_dir = os.path.join(get_package_share_directory('wheeled_navigation'), 'config')
    gen3 = LaunchConfiguration('robot_model').perform(context) == 'wheeled_gen3'
    if gen3:
        config_dir = os.path.join(config_dir, 'wheeled_gen3')
    params_file = os.path.join(config_dir, 'nav2_params.yaml')
    smoothing_config = None
    rewrites = {}
    if gen3:
        smoothing_config = os.path.join(config_dir, 'velocity_smoother.yaml')
        # Only resolve package-dependent paths at launch time.
        rewrites['bt_navigator.ros__parameters.default_nav_to_pose_bt_xml'] = os.path.join(
            config_dir, 'navigate_with_corner_recovery.xml')
        rewrites['planner_server.ros__parameters.GridBased.lattice_filepath'] = os.path.join(
            get_package_share_directory('nav2_smac_planner'), 'sample_primitives',
            '5cm_resolution', '0.5m_turning_radius', 'diff', 'output.json')
    elif LaunchConfiguration('exploration').perform(context) == 'true':
        rewrites.update({
            'allow_unknown': 'false',
            'planner_server.ros__parameters.GridBased.tolerance': '0.10',
            'required_movement_radius': '0.12',
            'movement_time_allowance': '20.0',
        })
    if rewrites:
        params_file = RewrittenYaml(
            source_file=params_file, root_key=None, param_rewrites=rewrites, convert_types=True,
        )

    base_cmd_vel = '/diff_drive_controller/cmd_vel'
    raw_cmd_vel = LaunchConfiguration('smoothed_cmd_vel_input')
    cmd_vel_remapping = [('cmd_vel', raw_cmd_vel if smoothing_config else base_cmd_vel)]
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

    managed_nodes = [
        'planner_server', 'controller_server', 'smoother_server', 'behavior_server', 'bt_navigator',
    ]
    velocity_nodes = []
    if smoothing_config:
        velocity_nodes.append(Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[smoothing_config, sim_time, {'enable_stamped_cmd_vel': True}],
            remappings=[('cmd_vel', raw_cmd_vel), ('cmd_vel_smoothed', base_cmd_vel)],
        ))
        managed_nodes.insert(0, 'velocity_smoother')

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': managed_nodes
        }]

    )

    return [
        planner,
        controller,
        smoother,
        behavior,
        bt_navigator,
        *velocity_nodes,
        lifecycle_manager
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_model', default_value='wheeled', choices=['wheeled', 'wheeled_gen3']),
        DeclareLaunchArgument('smoothed_cmd_vel_input', default_value='/gen3/cmd_vel_raw'),
        DeclareLaunchArgument('odom_topic', default_value='/odometry/filtered'),
        DeclareLaunchArgument('exploration', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=navigation_nodes),
    ])

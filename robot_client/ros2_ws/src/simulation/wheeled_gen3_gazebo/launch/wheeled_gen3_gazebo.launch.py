import os
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def simulation_model():
    path = os.path.join(get_package_share_directory('wheeled_gen3_gazebo'),
                        'urdf', 'wheeled_gen3.sim.urdf.xacro')
    robot = ET.fromstring(xacro.process_file(path).toxml())
    for side, sign, y in [('left', -1, -0.0008), ('right', 1, 0.00005)]:
        name = f'gen3_robotiq_85_{side}_finger_tip_link'
        link = robot.find(f"link[@name='{name}']")
        if link is None or link.find('collision/geometry/mesh') is None:
            raise RuntimeError(f'Unexpected Robotiq collision model for {name}')
        # The 2F-85 pads touch at x = +/-25.26 mm in the tip frames.
        pad = link.find('collision')
        pad.remove(pad.find('geometry'))
        ET.SubElement(pad, 'origin', xyz=f'{sign * 0.02226} {y} 0.031')
        ET.SubElement(ET.SubElement(pad, 'geometry'), 'box', size='0.006 0.020 0.040')
        root = ET.SubElement(link, 'collision')
        ET.SubElement(root, 'origin', xyz=f'{sign * 0.009} {y} 0.005')
        ET.SubElement(ET.SubElement(root, 'geometry'), 'box', size='0.026 0.025 0.016')
    return ET.tostring(robot, encoding='unicode')


def generate_launch_description():
    package = FindPackageShare('wheeled_gen3_gazebo')
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('wheeled_gazebo'), 'launch', 'wheeled_gazebo.launch.py'
        ])),
        launch_arguments={'model_xml': simulation_model()}.items(),
    )
    controllers = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=[
            'gen3_arm_controller', 'gen3_gripper_controller', '--activate-as-group',
            '--controller-manager', '/controller_manager', '--controller-manager-timeout', '120',
            '--param-file', PathJoinSubstitution([package, 'config', 'controllers.yaml']),
        ],
    )
    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='wrist_camera_bridge',
        parameters=[{'config_file': PathJoinSubstitution([
            package, 'config', 'wrist_camera_bridge.yaml'])}],
    )
    localizer = Node(
        package="robot_pose_estimation", executable="carton_localizer",
        parameters=[
            PathJoinSubstitution([FindPackageShare('robot_pose_estimation'),
                                  'config', 'perception.yaml']),
            {"use_sim_time": True, "reliable_cloud": True},
        ], output="screen",
    )
    return LaunchDescription([robot, controllers, camera_bridge, localizer])

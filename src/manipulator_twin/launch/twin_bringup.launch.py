"""Digital twin Manipulator Pro (POSITION CONTROL) + GUI Forward/Inverse Kinematics, satu perintah.

  ros2 launch manipulator_twin twin_bringup.launch.py mode:=sim    gui:=true   # tanpa servo (semua mock)
  ros2 launch manipulator_twin twin_bringup.launch.py mode:=hybrid gui:=true   # Rev 6/7 servo H54-100 asli
  ros2 launch manipulator_twin twin_bringup.launch.py mode:=real   gui:=true   # 6 servo lengan asli

Argumen lain:
  gazebo:=false      tanpa Gazebo cermin (lebih ringan)
  gazebo_gui:=false  Gazebo jalan tanpa jendela
  rviz:=true         tampilkan robot di RViz

Arsitektur:
  MASTER  = ros2_control (waktu dinding) dengan arm_controller + gripper_controller, semuanya interface
            POSITION. Joint yang punya servo memakai dynamixel_hardware_interface (H54-100, Operating Mode 3),
            sisanya mock_components. Master satu-satunya yang memerintah robot dan sumber /joint_states.
  GAZEBO  = robot cermin di namespace /sim (hanya robot, tanpa arena), mengikuti /joint_states master
            lewat twin_bridge.
  GUI     = twin_gui (tab FK, IK) <-> kinematics_tool (manipulator_kinematics) -> /arm_controller.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

HW_COUNT = {'sim': '0', 'hybrid': '2', 'real': '6'}
TRUE = ('true', '1', 'yes')


def launch_setup(context):
    cfg = context.launch_configurations
    mode = cfg['mode']
    if mode not in HW_COUNT:
        raise RuntimeError('mode harus sim, hybrid, atau real (bukan "%s")' % mode)
    use_gazebo = cfg['gazebo'].lower() in TRUE
    gazebo_gui = cfg['gazebo_gui'].lower() in TRUE
    use_gui = cfg['gui'].lower() in TRUE
    use_rviz = cfg['rviz'].lower() in TRUE

    pkg_desc = get_package_share_directory('Manipulator_Pro_Gripper_Parent_description')
    robot_xacro = os.path.join(pkg_desc, 'urdf', 'Manipulator_Pro_Gripper_Parent.xacro')
    wall = {'use_sim_time': False}

    # ============================== MASTER (position control) ==============================
    master_urdf = xacro.process_file(robot_xacro, mappings={
        'use_hardware': 'true',
        'use_gazebo': 'false',
        'hardware_joint_count': HW_COUNT[mode],
        'use_hybrid_mock': 'true',
    }).toxml()
    master_description = {'robot_description': master_urdf}
    controllers = os.path.join(pkg_desc, 'config', 'ros2_controllers_position.yaml')

    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[master_description, wall]),
        Node(package='controller_manager', executable='ros2_control_node', output='screen',
             parameters=[master_description, controllers, wall]),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster', 'arm_controller', 'gripper_controller',
                        '--controller-manager', '/controller_manager',
                        '--controller-manager-timeout', '30']),
    ]

    # ============================== GAZEBO CERMIN (/sim), robot saja ==============================
    if use_gazebo:
        mirror_urdf = xacro.process_file(robot_xacro, mappings={'use_gazebo': 'true'}).toxml()
        gz_args = '-r -v 1 empty.sdf' + ('' if gazebo_gui else ' -s')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args}.items()))
        # robot_state_publisher /sim: sumber robot_description untuk gz_ros2_control dan spawn.
        # TF-nya dipisah ke /sim/tf supaya tidak bertabrakan dengan TF master.
        actions.append(Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', namespace='sim', output='screen',
            parameters=[{'robot_description': mirror_urdf}, wall],
            remappings=[('/tf', '/sim/tf'), ('/tf_static', '/sim/tf_static')]))
        actions.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge', output='screen',
            parameters=[{'config_file': os.path.join(pkg_desc, 'config', 'ros_gz_bridge_gazebo.yaml')}]))
        spawn = Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-topic', '/sim/robot_description', '-name', 'manipulator_pro',
                       '-allow_renaming', 'false', '-x', '0.0', '-y', '0.0', '-z', '0.0'])
        sim_spawner = Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=['joint_state_broadcaster', 'twin_follower',
                       '--controller-manager', '/sim/controller_manager',
                       '--controller-manager-timeout', '60'])
        bridge = Node(package='manipulator_twin', executable='twin_bridge', output='screen',
                      parameters=[wall])
        actions += [spawn,
                    RegisterEventHandler(OnProcessExit(target_action=spawn,
                                                       on_exit=[sim_spawner, bridge]))]

    # ============================== OPSIONAL ==============================
    if use_rviz:
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                            arguments=['-d', os.path.join(pkg_desc, 'config', 'frames.rviz')],
                            parameters=[wall]))
    if use_gui:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('manipulator_twin'), 'launch', 'gui.launch.py'))))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='sim',
                              description='sim (0 servo) | hybrid (Rev 6/7 servo) | real (6 servo lengan)'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='true = GUI Forward/Inverse Kinematics'),
        DeclareLaunchArgument('gazebo', default_value='true',
                              description='true = robot cermin di Gazebo (digital twin visual)'),
        DeclareLaunchArgument('gazebo_gui', default_value='true',
                              description='false = Gazebo tanpa jendela (lebih ringan)'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='true = tampilkan robot master di RViz'),
        OpaqueFunction(function=launch_setup),
    ])

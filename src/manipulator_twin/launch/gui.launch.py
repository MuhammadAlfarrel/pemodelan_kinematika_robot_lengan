"""GUI Forward/Inverse Kinematics Manipulator Pro + node perhitungan `kinematics_tool`.

Biasanya dipanggil oleh twin_bringup.launch.py (gui:=true). Bisa juga sendiri, asal master
(ros2_control + arm_controller) sudah jalan:

    ros2 launch manipulator_twin gui.launch.py
    ros2 launch manipulator_twin gui.launch.py dry_run:=true    # hanya menghitung, robot tidak digerakkan

Alur data:
    twin_gui  --/kin/fk_query, /kin/ik_query, /kin/move_joints-->  kinematics_tool
    kinematics_tool  --/kin/fk_result, /kin/ik_solutions, /kin/tcp_actual-->  twin_gui
    kinematics_tool  --FollowJointTrajectory-->  /arm_controller (position control)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

TRUE = ('true', '1', 'yes')


def _setup(context):
    dry_run = context.launch_configurations['dry_run'].lower() in TRUE
    kin_params = os.path.join(get_package_share_directory('manipulator_kinematics'),
                              'config', 'kinematics.yaml')
    wall = {'use_sim_time': False}
    return [
        Node(package='manipulator_kinematics', executable='kinematics_tool', name='kinematics_tool',
             output='screen', parameters=[kin_params, {'dry_run': dry_run}, wall]),
        Node(package='manipulator_twin', executable='twin_gui', name='twin_gui', output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='true = kinematics_tool hanya menghitung, tidak menggerakkan robot'),
        OpaqueFunction(function=_setup),
    ])

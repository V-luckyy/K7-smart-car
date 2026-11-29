"""只用 RViz 看 K7 模型，不开 Gazebo。

用途：改完 xacro 之后先在这里确认外观 / TF 树对不对，再进仿真。
    ros2 launch k7_description display.launch.py
    ros2 launch k7_description display.launch.py gui:=true     # 拖动轮子
    ros2 launch k7_description display.launch.py sim:=true     # 连 Gazebo 插件一起加载
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('k7_description')
    urdf = os.path.join(share, 'urdf', 'k7_robot.urdf.xacro')
    rviz_config = os.path.join(share, 'config', 'k7_rviz.rviz')

    sim = LaunchConfiguration('sim')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    robot_description = ParameterValue(
        Command(['xacro ', urdf, ' sim:=', sim]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false',
                              description='是否加载 Gazebo 插件（仅看模型时不需要）'),
        DeclareLaunchArgument('gui', default_value='false',
                              description='用 joint_state_publisher_gui 拖动轮子'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='是否自动打开 RViz'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen',
             parameters=[{'robot_description': robot_description}]),

        # 连续关节没有 /joint_states 就没有 TF，补一个默认值发布者。
        # gui:=true 时改用带滑块的版本，二选一，避免两个发布者打架。
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             output='screen', condition=UnlessCondition(gui)),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             output='screen', condition=IfCondition(gui)),

        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', rviz_config], condition=IfCondition(rviz)),
    ])

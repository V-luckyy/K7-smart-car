import hashlib
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def build(context):
    arg = lambda key: LaunchConfiguration(key).perform(context)
    profile, algorithm = arg('profile'), arg('algorithm')
    if profile not in ('manual', 'trajectory', 'formation'):
        raise ValueError('profile must be manual, trajectory or formation')
    if algorithm != 'apf_stanley':
        raise ValueError('algorithm must be apf_stanley; other algorithms are not implemented')
    if arg('test_mode') != 'no_perception':
        raise ValueError('simulation runs test_mode:=no_perception only; the gz camera is monocular '
                         'and stereo_obstacles needs one side-by-side frame')
    config_file = os.path.abspath(arg('config'))
    with open(config_file, 'rb') as stream:
        config_bytes = stream.read()
    config = yaml.safe_load(config_bytes)
    common, base, odom = config['common'], 'base_link', 'odom'
    # 封闭场地无遮挡，放宽 guard 限速；实车配置仍是 0.05
    speed_limit = float(arg('test_speed_limit'))
    if not 0 < speed_limit <= common['wheel_limit']:
        raise ValueError('test_speed_limit must be >0 and <= wheel_limit')
    nodes = []

    def node(package, executable, extra=None, common_keys=()):
        params = dict(config.get(executable, {}))
        params.update({k: common[k] for k in common_keys})
        params.update(extra or {})
        params.setdefault('use_sim_time', True)
        nodes.append(Node(package=package, executable=executable, name=executable,
                          parameters=[params], output='screen'))

    world = os.path.abspath(arg('world'))
    gz_args = f'-s {world} -r' if arg('headless').lower() == 'true' else f'{world} -r'
    nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items()))

    robot = ParameterValue(Command(['xacro ', os.path.join(
        get_package_share_directory('k7_description'), 'urdf', 'k7_robot.urdf.xacro'),
        ' sim:=true']), value_type=str)
    nodes.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                      parameters=[{'robot_description': robot, 'use_sim_time': True}], output='screen'))
    nodes.append(Node(package='ros_gz_sim', executable='create', output='screen',
                      arguments=['-topic', 'robot_description', '-name', 'k7_robot', '-z', arg('spawn_z')]))
    nodes.append(Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                      parameters=[{'config_file': os.path.join(
                          get_package_share_directory('k7_sim'), 'config', 'gazebo_bridge.yaml')}]))
    # DiffDrive 的 tf_topic 经桥接会丢 parent frame，TF 改由本节点从 /odom 发
    nodes.append(Node(package='k7_sim', executable='odom_tf_broadcaster', output='screen',
                      parameters=[{'use_sim_time': True}]))
    if arg('rviz').lower() == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', os.path.join(get_package_share_directory('k7_description'),
                                          'config', 'k7_rviz.rviz')],
            parameters=[{'use_sim_time': True}]))

    node('k7_control', 'command_guard', dict(base_frame=base, no_perception_test=True,
         test_speed_limit=speed_limit), ('track', 'wheel_limit'))
    node('k7_tasks', 'task_manager', dict(profile=profile, base_frame=base, odom_frame=odom,
         publish_fleet=False), ('wheel_limit', 'sensor_timeout'))
    if profile != 'manual':
        node('k7_control', 'controller_node', dict(algorithm=algorithm, base_frame=base, odom_frame=odom,
             no_perception_test=True, test_speed_limit=speed_limit),
             ('track', 'wheel_limit', 'sensor_timeout', 'stop_distance'))
    node('k7_experiment', 'experiment_recorder', dict(enabled=arg('record').lower() == 'true',
         config_file=config_file, config_sha256=hashlib.sha256(config_bytes).hexdigest(),
         profile=profile, algorithm=algorithm, test_mode=arg('test_mode')))
    return nodes


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory('k7_bringup'), 'config', 'robot.yaml')
    default_world = os.path.join(get_package_share_directory('k7_sim'), 'worlds', 'k7_empty.sdf')
    arguments = dict(profile='trajectory', algorithm='apf_stanley', config=default_config,
                     world=default_world, test_mode='no_perception', test_speed_limit='0.3',
                     spawn_z='0.01', headless='false', rviz='true', record='false')
    return LaunchDescription([DeclareLaunchArgument(key, default_value=value) for key, value in arguments.items()]
                             + [OpaqueFunction(function=build)])

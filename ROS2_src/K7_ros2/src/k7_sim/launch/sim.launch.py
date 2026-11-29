"""K7 Gazebo 仿真总启动。

和实车的 robot.launch.py 是同一套控制栈，唯一区别是"机器人本体从哪来"：

    实车：serial_bridge  →  /odom + odom→base_footprint TF
    仿真：gz DiffDrive   →  /odom + odom→base_footprint TF   （这里）
所以本文件起的是 command_guard / controller_node / task_manager，
**不起 serial_bridge**——两个 odom 源头会打架。

    ros2 launch k7_sim sim.launch.py
    ros2 launch k7_sim sim.launch.py profile:=manual      # 手动 teleop
    ros2 launch k7_sim sim.launch.py headless:=true       # 不开 gz 图形界面

节点清单与 k7_bringup/launch/robot.launch.py 保持一致，改那边时这里要同步。
"""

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

# 模型根是 base_footprint（贴地），所以落座高度只需留一点余量避免与地面穿插；
# 轮底自动落在 z=0，与 k7_common.xacro 的 footprint_offset 推导一致
DEFAULT_SPAWN_Z = '0.01'

# URDF 里的 frame 名，与实车一致；k7_control 的 base_frame 参数就取这个
BASE_FRAME = 'base_link'
ODOM_FRAME = 'odom'


def build(context):
    arg = lambda key: LaunchConfiguration(key).perform(context)
    profile, algorithm, test_mode = arg('profile'), arg('algorithm'), arg('test_mode')
    if profile not in ('manual', 'trajectory', 'formation'):
        raise ValueError('profile must be manual, trajectory or formation')
    if algorithm != 'apf_stanley':
        raise ValueError('algorithm must be apf_stanley; other algorithms are not implemented')
    if test_mode not in ('none', 'no_perception'):
        raise ValueError('test_mode must be none or no_perception')
    if test_mode == 'none':
        raise ValueError(
            'test_mode:=none 需要 k7_camera/stereo_obstacles 的左右并排双目图，'
            '而仿真相机是单目。请用默认的 test_mode:=no_perception，'
            '或先把 k7_description/urdf/k7_gazebo.xacro 的相机改成并排双目。')
    no_perception_test = test_mode == 'no_perception'

    config_file = os.path.abspath(arg('config'))
    with open(config_file, 'rb') as stream:
        config_bytes = stream.read()
    config = yaml.safe_load(config_bytes)
    common = config['common']

    # command_guard 自己校验 0 < test_speed_limit <= wheel_limit，超了会抛 ValueError
    test_speed_limit = float(arg('test_speed_limit'))
    if not 0 < test_speed_limit <= common['wheel_limit']:
        raise ValueError(
            f'test_speed_limit={test_speed_limit} 超出范围，'
            f'必须 >0 且 <= wheel_limit({common["wheel_limit"]})')

    nodes = []

    def node(package, executable, extra=None, common_keys=()):
        params = dict(config.get(executable, {}))
        params.update({k: common[k] for k in common_keys})
        params.update(extra or {})
        # 仿真时钟：K7 各节点靠时间戳判新鲜度，必须与 gz /clock 对齐
        params.setdefault('use_sim_time', True)
        nodes.append(Node(package=package, executable=executable, name=executable,
                          parameters=[params], output='screen'))

    world = os.path.abspath(arg('world'))
    headless = arg('headless').lower() == 'true'
    gz_args = f'{world} -r' if not headless else f'-s {world} -r'

    # ---- 仿真侧：gz sim + 模型 + 桥接 ----
    nodes.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items()))

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(
            get_package_share_directory('k7_description'), 'urdf', 'k7_robot.urdf.xacro'),
            ' sim:=true']), value_type=str)

    nodes.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                      output='screen',
                      parameters=[{'robot_description': robot_description,
                                   'use_sim_time': True}]))

    nodes.append(Node(package='ros_gz_sim', executable='create', output='screen',
                      arguments=['-topic', 'robot_description',
                                 '-name', 'k7_robot',
                                 '-z', arg('spawn_z')]))

    nodes.append(Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                      parameters=[{'config_file': os.path.join(
                          get_package_share_directory('k7_sim'),
                          'config', 'gazebo_bridge.yaml')}]))

    # odom → base_footprint 的 TF。
    # 不用 DiffDrive 的 <tf_topic>：它发 gz.msgs.Pose_V，桥接成 TFMessage 后
    # parent frame 会丢，tf2 里查不到 odom。这个节点直接读 /odom 自己发。
    nodes.append(Node(package='k7_sim', executable='odom_tf_broadcaster', output='screen',
                      parameters=[{'use_sim_time': True}]))

    if arg('rviz').lower() == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', output='screen',
                          arguments=['-d', os.path.join(
                              get_package_share_directory('k7_description'),
                              'config', 'k7_rviz.rviz')],
                          parameters=[{'use_sim_time': True}]))

    # ---- K7 控制链路（与 robot.launch.py 相同，但没有 serial_bridge）----
    node('k7_control', 'command_guard',
         dict(base_frame=BASE_FRAME, no_perception_test=no_perception_test,
              test_speed_limit=test_speed_limit),
         ('track', 'wheel_limit'))

    node('k7_tasks', 'task_manager',
         dict(profile=profile, base_frame=BASE_FRAME, odom_frame=ODOM_FRAME,
              publish_fleet=False),
         ('wheel_limit', 'sensor_timeout'))

    if profile != 'manual':
        node('k7_control', 'controller_node',
             dict(algorithm=algorithm, base_frame=BASE_FRAME, odom_frame=ODOM_FRAME,
                  no_perception_test=no_perception_test,
                  test_speed_limit=test_speed_limit),
             ('track', 'wheel_limit', 'sensor_timeout', 'stop_distance'))

    if arg('record').lower() == 'true':
        node('k7_experiment', 'experiment_recorder',
             dict(enabled=True, config_file=config_file,
                  config_sha256=hashlib.sha256(config_bytes).hexdigest(),
                  profile=profile, algorithm=algorithm, test_mode=test_mode))

    return nodes


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory('k7_bringup'),
                                  'config', 'robot.yaml')
    default_world = os.path.join(get_package_share_directory('k7_sim'),
                                 'worlds', 'k7_empty.sdf')
    arguments = dict(
        profile='trajectory',
        algorithm='apf_stanley',
        config=default_config,
        world=default_world,
        test_mode='no_perception',   
        test_speed_limit='0.3',      
        spawn_z=DEFAULT_SPAWN_Z,
        headless='false',
        rviz='true',
        record='false',
    )
    return LaunchDescription(
        [DeclareLaunchArgument(key, default_value=value) for key, value in arguments.items()]
        + [OpaqueFunction(function=build)])

import math
import hashlib
import json
import os
import random
import xml.etree.ElementTree as ET
import yaml

from ament_index_python.packages import get_package_share_directory
from k7_tasks.ref_path import INITIAL_FORMATION, SHAPES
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
    if arg('test_mode') != 'no_perception':
        raise ValueError('simulation runs test_mode:=no_perception only; the gz camera is monocular '
                         'and stereo_obstacles needs one side-by-side frame')
    config_file = os.path.abspath(arg('config'))
    with open(config_file, 'rb') as stream:
        config_bytes = stream.read()
    config = yaml.safe_load(config_bytes)
    common = config['common']
    layout = arg('layout')
    fleet = layout != 'single'
    init_gap = float(arg('initial_column_spacing'))
    if not (0.3 <= init_gap <= 2.5 and math.isfinite(init_gap)):
        raise ValueError('initial_column_spacing must be in [0.3, 2.5]')
    init_slots = {'car1': (0.0, 0.0), 'car2': (init_gap, 0.0), 'car3': (2.0 * init_gap, 0.0)}
    slots = init_slots if fleet else {'': (0.0, 0.0)}
    rear_limit = arg('car3_start_limit') == 'true'
    start_task = arg('start_task').lower() == 'true'
    if start_task and not fleet:
        raise ValueError('start_task requires layout:=column, triangle or ring')
    sim_share = get_package_share_directory('k7_sim')
    description_share = get_package_share_directory('k7_description')
    # 封闭场地无遮挡，放宽 guard 限速；实车配置仍是 0.05
    speed_limit = float(arg('test_speed_limit'))
    common['wheel_limit'] = float(arg('sim_wheel_limit') or common['wheel_limit'])
    values = [float(v) for v in arg('car_speed_limits').split(',')] if arg('car_speed_limits') else [speed_limit]*3
    if len(values) != 3 or not math.isfinite(common['wheel_limit']) or not all(0 < v <= common['wheel_limit'] for v in values):
        raise ValueError('three car_speed_limits must be positive and within sim_wheel_limit')
    limits = dict(zip(INITIAL_FORMATION, values))
    cruise = float(arg('cruise_speed'))
    planning = {key: float(arg(key)) for key in ('lateral_accel', 'plan_accel', 'plan_brake')}
    if not all(math.isfinite(v) and v > 0 for v in planning.values()):
        raise ValueError('planning accelerations must be finite and positive')
    if start_task and not 0 < cruise <= limits['car1']:
        raise ValueError('cruise_speed must be positive and within car1 speed limit')
    seed = int(arg('random_seed'))
    delay = float(arg('link_delay_ms'))
    if not 0 <= delay <= 200:
        raise ValueError('link_delay_ms must be in [0, 200]')
    geometry = {k: float(arg(k)) for k in ('circle_radius','triangle_gap','triangle_half_width','column_spacing','ring_radius')}
    if not (0 < geometry['circle_radius'] and math.isfinite(geometry['circle_radius']) and
            .3 <= geometry['triangle_gap'] <= 5 and .15 <= geometry['triangle_half_width'] <= 2 and
            .3 <= geometry['ring_radius'] <= 2.3 and .3 <= geometry['column_spacing'] <= 2.5):
        raise ValueError('invalid circle radius or formation dimensions')
    # An omitted override preserves the original random_seed CLI behaviour.
    def spread(key, legacy):
        value = arg(key)
        return float(value) if value else (legacy if seed >= 0 else 0.)
    mass_pct, accel_pct = spread('mass_pct',10.), spread('accel_pct',20.)
    link = dict(link_jitter_ms=float(arg('link_jitter_ms')), loss_pct=float(arg('loss_pct')),
                xy_noise_std_m=spread('xy_noise_std_m',.0005))
    if not (0 <= mass_pct < 100 and 0 <= accel_pct < 100 and 0 <= link['loss_pct'] <= 100 and
            0 <= link['link_jitter_ms'] <= 200 and 0 <= link['xy_noise_std_m'] <= 1):
        raise ValueError('invalid simulation disturbance range')
    rng = random.Random(seed)
    dynamics = {}
    nodes = []

    def node(namespace, package, executable, extra, common_keys=()):
        params = dict(config.get(executable, {}))
        params.update({k: common[k] for k in common_keys})
        params.update(extra or {})
        params.setdefault('use_sim_time', True)
        # RCL treats bare y/n as booleans. Preserve each recorder column as a
        # quoted string when passing the configured string array to ROS.
        ros_args = []
        if executable == 'experiment_recorder' and 'variables' in params:
            ros_args = ['-p', 'variables:=' + json.dumps(params.pop('variables'))]
        nodes.append(Node(package=package, executable=executable, name=executable,
                          namespace=namespace, parameters=[params], ros_arguments=ros_args,
                          output='screen'))

    world = os.path.abspath(arg('world'))
    gz_args = f'-s {world} -r' if arg('headless').lower() == 'true' else f'{world} -r'
    nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items()))

    # Spawn and odom alignment describe the initial column, even for a triangle goal.
    algo_extra = json.loads(arg('algo_params_json')) if arg('algo_params_json') else {}
    gain_file = arg('gain_file')
    csv_dir = arg('csv_dir')
    role_index = {'': 0, 'car1': 0, 'car2': 1, 'car3': 2}
    for car, (gap, lateral) in slots.items():
        role='leader' if car in ('','car1') else 'follower'
        alg=config.get('panel_controllers',{}).get(role,{})
        selected=alg.get('id',algorithm)
        if selected=='auto': selected='stanley'
        overrides={**alg.get('params',{}), **algo_extra}
        from k7_control.plugins import catalog
        spec = catalog()[selected]
        control_point=0. if spec['reference_point']=='axle' else overrides.get('control_point',config['controller_node']['control_point'])
        if 'role' in spec['parameters'] and 'role' not in overrides:
            overrides['role'] = role_index.get(car, 0)
        speed_limit = limits[car or 'car1']
        prefix = car + '/' if car else ''
        base, odom = prefix + 'base_link', prefix + 'odom'
        vehicle_profile = profile
        if fleet and profile != 'manual':
            vehicle_profile = 'trajectory' if car == 'car1' else 'formation'
        mass = round(rng.uniform(2.5*(1-mass_pct/100), 2.5*(1+mass_pct/100)), 4) if mass_pct else 2.5
        accel = round(rng.uniform(1-accel_pct/100, 1+accel_pct/100), 4) if accel_pct else 1.0
        dynamics[car] = dict(body_mass_kg=mass, accel_limit_m_s2=accel)
        robot = ParameterValue(Command(['xacro ', os.path.join(description_share, 'urdf',
            'k7_robot.urdf.xacro'), f" sim_contacts:={arg('contact_sensors')}", f' sim:=true sim_body_mass:={mass} sim_accel:={accel}', ' sim_prefix:=' + prefix if car else '']),
            value_type=str)
        nodes.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
            namespace=car, parameters=[{'robot_description': robot, 'frame_prefix': prefix,
                                        'use_sim_time': True}], output='screen'))
        nodes.append(Node(package='ros_gz_sim', executable='create', namespace=car, output='screen',
            arguments=['-topic', '/' + prefix + 'robot_description', '-name', car or 'k7_robot',
                       '-x', str(-gap), '-y', str(lateral), '-z', arg('spawn_z')]))
        nodes.append(Node(package='k7_sim', executable='odom_tf_broadcaster', namespace=car,
                          parameters=[{'use_sim_time': True}], output='screen'))
        alignment = dict(control_point=control_point)
        if fleet:
            alignment = dict(formation_alignment_confirmed=True, fleet_frame='fleet', synchronized_start=start_task,
                             fleet_x=-gap, fleet_y=lateral, fleet_yaw=0.0)
            if car == 'car1' and start_task:
                alignment.update(fleet_speed_limit=speed_limit, control_point=control_point)
            if car != 'car1':
                alignment.update(gap_gain=2.0, column_start_gap=gap, control_point=control_point)
            if car == 'car3':
                alignment['rear_start_limit'] = rear_limit
            nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                namespace=car, name='fleet_to_odom', arguments=['--x', str(-gap), '--y',
                str(lateral), '--frame-id', 'fleet', '--child-frame-id', odom],
                parameters=[{'use_sim_time': True}]))
        node(car, 'k7_control', 'command_guard', dict(base_frame=base, lateral_accel_limit=planning['lateral_accel'], no_perception_test=True,
             test_speed_limit=speed_limit), ('track', 'wheel_limit'))
        node(car, 'k7_tasks', 'task_manager', dict(profile=vehicle_profile, base_frame=base,
             odom_frame=odom, publish_fleet=(car == 'car1'), **alignment), ('wheel_limit', 'sensor_timeout'))
        if vehicle_profile != 'manual':
            ctrl_extra = dict(**overrides, algorithm=selected, base_frame=base,
                odom_frame=odom, no_perception_test=True, test_speed_limit=speed_limit)
            if gain_file:
                ctrl_extra['gain_file'] = gain_file
            if csv_dir:
                ctrl_extra['algo_log_path'] = os.path.join(os.path.expanduser(csv_dir), f'algo_{car or "car1"}.csv')
            node(car, 'k7_control', 'controller_node', ctrl_extra,
                 ('track', 'wheel_limit', 'sensor_timeout', 'stop_distance'))
        node(car, 'k7_experiment', 'experiment_recorder', dict(enabled=arg('record').lower() == 'true',
             config_file=config_file, config_sha256=hashlib.sha256(config_bytes).hexdigest(),
             profile=vehicle_profile, algorithm=selected, test_mode=arg('test_mode')))

    bridge_file = os.path.join(sim_share, 'config', 'gazebo_bridge.yaml')
    with open(bridge_file) as stream:
        bridge_specs = yaml.safe_load(stream)
    # Gazebo always exposes the world clock; its global /clock alias can be absent.
    world_name = ET.parse(world).find('world').attrib['name']
    bridge_args, remaps = [], []
    for spec in bridge_specs:
        direction = {'GZ_TO_ROS': '[', 'ROS_TO_GZ': ']'}[spec['direction']]
        types = '@' + spec['ros_type_name'] + direction + spec['gz_type_name']
        if spec['ros_topic_name'] == '/clock':
            clock = f'/world/{world_name}/clock'
            bridge_args.append(clock + types)
            remaps.append((clock, '/clock'))
        else:
            for car in slots:
                prefix = '/' + car if car else ''
                gz_topic = prefix + spec['gz_topic_name']
                ros_topic = prefix + spec['ros_topic_name']
                bridge_args.append(gz_topic + types)
                if gz_topic != ros_topic:
                    remaps.append((gz_topic, ros_topic))
    nodes.append(Node(package='ros_gz_bridge', executable='parameter_bridge',
                      arguments=bridge_args, remappings=remaps, output='screen'))
    if arg('rviz').lower() == 'true':
        rviz = (os.path.join(sim_share, 'config', 'fleet.rviz') if fleet else
                os.path.join(description_share, 'config', 'k7_rviz.rviz'))
        nodes.append(Node(package='rviz2', executable='rviz2', arguments=['-d', rviz],
                          parameters=[{'use_sim_time': True}], output='screen'))
    if start_task:
        nodes.append(Node(package='k7_sim', executable='formation_mission', respawn=arg('wait_for_start')=='true' and not arg('csv_dir'), respawn_delay=0.5, parameters=[
            {'route_file': ParameterValue(arg('route_file'),value_type=str), 'wait_for_start': arg('wait_for_start') == 'true', 'car3_start_limit': rear_limit, 'layout': layout, 'shape': arg('shape'), 'cruise_speed': cruise, 'use_sim_time': True,
             'initial_column_spacing': init_gap,
             'car_limits': values, 'wheel_limit': common['wheel_limit'], 'track': common['track'],
             'yaw_limit': config['command_guard']['max_angular'], **planning, **geometry, **link, 'link_delay_ms': delay, 'seed': seed, 'dynamics': json.dumps(dynamics),
             'truth_topic': ParameterValue(arg('truth_topic'), value_type=str),
             'csv_dir': ParameterValue(arg('csv_dir'), value_type=str)}], output='screen'))
    return nodes


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory('k7_bringup'), 'config', 'robot.yaml')
    default_world = os.path.join(get_package_share_directory('k7_sim'), 'worlds', 'k7_empty.sdf')
    arguments = dict(profile='trajectory', algorithm='auto', config=default_config,
                     world=default_world, test_mode='no_perception', test_speed_limit='0.3',
                     spawn_z='0.01', headless='false', rviz='true', record='false')
    choices = {'layout': ['single', 'column', 'triangle', 'ring'], 'shape': list(SHAPES), 'car3_start_limit': ['true','false'], 'contact_sensors': ['true','false']}
    arguments.update(ring_radius='0.6', circle_radius='2.0', triangle_gap='0.9', triangle_half_width='0.5', column_spacing='0.5',
                     initial_column_spacing='0.5', algo_params_json='', gain_file='',
                     link_jitter_ms='0', loss_pct='0', xy_noise_std_m='', mass_pct='', accel_pct='')
    arguments.update(route_file='', wait_for_start='false', contact_sensors='false', car3_start_limit='true', car_speed_limits='', sim_wheel_limit='', lateral_accel='0.14', plan_accel='0.18', plan_brake='0.18', truth_topic='', cruise_speed='0.10', csv_dir='', link_delay_ms='0', random_seed='-1', layout='single', shape='spiral', start_task='false')
    declared = [DeclareLaunchArgument(key, default_value=value, choices=choices.get(key))
                for key, value in arguments.items()]
    return LaunchDescription(declared + [OpaqueFunction(function=build)])

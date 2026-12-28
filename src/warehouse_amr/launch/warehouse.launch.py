"""Bring up the lift carrier, warehouse, and the selected localization stack."""
import importlib.util
import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.actions import RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit, OnShutdown
from launch_ros.actions import Node
import xacro
import yaml


def share(package, relative=''):
    return Path(get_package_share_directory(package)) / relative


def option(context, name):
    return context.launch_configurations[name]


def enabled(context, name):
    value = option(context, name).lower()
    if value not in ('true', 'false'):
        raise ValueError(f'{name} принимает true или false')
    return value == 'true'


def lifecycle(name, nodes):
    return Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                name=name, output='screen', parameters=[{
                    'use_sim_time': True, 'autostart': True, 'node_names': nodes,
                    'bond_timeout': 8.0,
                }])


def navigation(mode, params, map_path):
    services = [
        ('nav2_controller', 'controller_server', 'controller_server'),
        ('nav2_smoother', 'smoother_server', 'smoother_server'),
        ('nav2_planner', 'planner_server', 'planner_server'),
        ('nav2_behaviors', 'behavior_server', 'behavior_server'),
        ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother'),
        ('nav2_collision_monitor', 'collision_monitor', 'collision_monitor'),
        ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
    ]
    actions = []
    if mode == 'nav':
        actions.extend([
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 parameters=[{'use_sim_time': True, 'yaml_filename': map_path}]),
            Node(package='nav2_amcl', executable='amcl', name='amcl',
                 parameters=[params, {'use_sim_time': True}]),
            lifecycle('lifecycle_manager_localization', ['map_server', 'amcl']),
        ])
    else:
        actions.append(Node(package='slam_toolbox', executable='async_slam_toolbox_node',
                            name='slam_toolbox', output='screen', parameters=[
                                str(share('warehouse_amr', 'config/slam.yaml')),
                                {'use_lifecycle_manager': True},
                            ]))
        actions.append(lifecycle('lifecycle_manager_slam', ['slam_toolbox']))

    for package, executable, name in services:
        remappings = [('cmd_vel', 'cmd_vel_nav')] if name in (
            'controller_server', 'behavior_server', 'velocity_smoother',
        ) else []
        overrides = {'use_sim_time': True}
        if name == 'bt_navigator' and mode == 'nav':
            overrides['default_nav_to_pose_bt_xml'] = str(
                share('warehouse_amr', 'config/navigate.xml'))
        actions.append(Node(package=package, executable=executable, name=name,
                            parameters=[params, overrides],
                            remappings=remappings, output='screen'))
    actions.append(lifecycle('lifecycle_manager_navigation', [item[2] for item in services]))
    return actions


def build_launch(context):
    mode = option(context, 'mode')
    if mode not in ('sim', 'slam', 'nav'):
        raise ValueError('Допустимые значения mode: sim, slam и nav')
    demo = enabled(context, 'demo')
    if demo and mode != 'nav':
        raise ValueError('Для демонстрации нужен режим nav')
    map_path = option(context, 'map')
    if mode == 'nav' and map_path and not Path(map_path).is_file():
        raise ValueError(f'Карта не найдена: {map_path}')
    config = share('warehouse_amr', 'config')
    scene_spec = importlib.util.spec_from_file_location(
        'warehouse_scene', share('warehouse_amr', 'scene.py'))
    scene = importlib.util.module_from_spec(scene_spec)
    scene_spec.loader.exec_module(scene)

    generated = tempfile.TemporaryDirectory(prefix='warehouse-amr-')
    work = Path(generated.name)
    world = work / 'warehouse.sdf'
    film = enabled(context, 'film')
    world.write_text(scene.make_world(shadows=enabled(context, 'shadows'), film=film),
                     encoding='utf-8')
    if not map_path:
        map_path = str(scene.make_map(work))
    description = xacro.process_file(str(share('warehouse_amr', 'urdf/carrier.urdf.xacro')),
                                     mappings={'controllers': str(config / 'controllers.yaml'),
                                               'camera': 'true'}).toxml()
    urdf = work / 'carrier.urdf'
    urdf.write_text(description, encoding='utf-8')
    bridge = yaml.safe_load((config / 'bridge.yaml').read_text(encoding='utf-8'))
    if film:
        for name in scene.CAMERAS:
            bridge.append({
                'gz_topic_name': f'/film/{name}', 'ros_topic_name': f'/film/{name}',
                'gz_type_name': 'gz.msgs.Image', 'ros_type_name': 'sensor_msgs/msg/Image',
                'direction': 'GZ_TO_ROS', 'lazy': True,
            })
    bridge_file = work / 'bridge.yaml'
    bridge_file.write_text(yaml.safe_dump(bridge), encoding='utf-8')

    gui = enabled(context, 'gui')
    sim_command = ['gz', 'sim', '-v', '2', '--force-version', '8']
    plugin_paths = [str(Path(get_package_prefix(pkg)) / 'lib')
                    for pkg in ('warehouse_amr', 'gz_ros2_control')]
    plugin_paths.extend(filter(None, os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '').split(os.pathsep)))
    gazebo = ExecuteProcess(
        cmd=[*sim_command, '-r', '-s', '--headless-rendering', str(world)],
        additional_env={'GZ_SIM_SYSTEM_PLUGIN_PATH': os.pathsep.join(plugin_paths)},
        output='screen', name='gazebo_server')
    gazebo_gui = ExecuteProcess(
        cmd=[*sim_command, '-g', '--gui-config', str(config / 'warehouse.gui')],
        output='screen', name='gazebo_gui')
    demo_client = ExecuteProcess(
        cmd=[str(Path(get_package_prefix('warehouse_amr')) / 'lib/warehouse_amr/deliver'), '3', 'B'],
        output='screen', name='showcase_job')

    def cleanup(_context):
        generated.cleanup()
        return []

    spawn_x, spawn_y, spawn_yaw = scene.SPAWN
    spawn = Node(package='ros_gz_sim', executable='create', name='spawn_carrier', output='screen',
                 arguments=['-world', scene.WORLD, '-name', 'carrier', '-file', str(urdf),
                            '-x', str(spawn_x), '-y', str(spawn_y), '-z', '0.012',
                            '-Y', str(spawn_yaw)])
    spawners = Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=['joint_state_broadcaster', 'drive_controller',
                               '--controller-manager-timeout', '90',
                               '--switch-timeout', '25', '--service-call-timeout', '30'])

    def after_spawn(event, _context):
        if event.returncode != 0:
            return [Shutdown(reason='Не удалось добавить робота в Gazebo')]
        return [spawners]

    def after_gazebo(_event, launch_context):
        if not launch_context.is_shutdown:
            return [Shutdown(reason='Gazebo завершил работу')]
        return []

    def after_spawners(event, launch_context):
        if launch_context.is_shutdown:
            return []
        if event.returncode != 0:
            return [Shutdown(reason='Не удалось запустить ROS 2 Control')]
        launched = [gazebo_gui] if gui else []
        if demo:
            launched.append(demo_client)
        return launched

    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=after_spawn)),
        RegisterEventHandler(OnProcessExit(target_action=spawners, on_exit=after_spawners)),
        RegisterEventHandler(OnProcessExit(target_action=gazebo, on_exit=after_gazebo)),
        gazebo,
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'use_sim_time': True, 'robot_description': description}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='warehouse_bridge',
             output='screen', parameters=[{'config_file': str(bridge_file)}]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen', parameters=[str(config / 'ekf.yaml')],
             remappings=[('odometry/filtered', '/odom')]),
        Node(package='warehouse_amr', executable='dispatcher', output='screen',
             parameters=[{'use_sim_time': True, 'accept_jobs': mode == 'nav',
                          'demo_obstacle': demo or enabled(context, 'demo_obstacle')}]),
        spawn,
    ]
    if mode != 'sim':
        actions.extend(navigation(mode, str(config / 'nav2.yaml'), map_path))
    if enabled(context, 'rviz'):
        actions.append(Node(package='rviz2', executable='rviz2', output='screen',
                            arguments=['-d', str(share('warehouse_amr', 'rviz/warehouse.rviz'))],
                            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='nav',
                              description='Симуляция (sim), картирование (slam) или навигация (nav)'),
        DeclareLaunchArgument('map', default_value='',
                              description='Путь к YAML сохранённой карты для режима nav'),
        DeclareLaunchArgument('gui', default_value='true', description='Открыть окно Gazebo'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Открыть карту, лидар и маршрут в RViz'),
        DeclareLaunchArgument('shadows', default_value='false',
                              description='Включить тени'),
        DeclareLaunchArgument('film', default_value='false',
                              description='Подключить обзорные камеры для записи'),
        DeclareLaunchArgument('demo_obstacle', default_value='false',
                              description='Добавить препятствие в проход после подъёма груза'),
        DeclareLaunchArgument('demo', default_value='false',
                              description='Автоматически отправить задание № 03 в зону B'),
        OpaqueFunction(function=build_launch),
    ])

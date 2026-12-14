# MIT License
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_setup(context, *args, **kwargs):
    share = get_package_share_directory('f1tenth_gym_ros')
    challenge = LaunchConfiguration('challenge').perform(context).strip()
    speedup_str = LaunchConfiguration('sim_speedup').perform(context).strip()

    cfg_name = 'sim_challenge1.yaml' if challenge == '1' else 'sim.yaml'
    config = os.path.join(share, 'config', cfg_name)
    with open(config, 'r') as f:
        cfg = yaml.safe_load(f)['bridge']['ros__parameters']

    num_agent = int(cfg.get('num_agent', 1 if challenge == '1' else 4))
    map_path = cfg['map_path']
    if not os.path.isfile(map_path + '.yaml'):
        fallback_map = os.path.expanduser(
            '~/F1Tenth-Repository/src/f1tenth_gym_ros/maps/' + os.path.basename(map_path)
        )
        if os.path.isfile(fallback_map + '.yaml'):
            map_path = fallback_map

    results_name = 'lap_results_challenge1.txt' if challenge == '1' else 'lap_results_4cars.txt'
    results_file = os.path.expanduser(f'~/F1Tenth-Repository/final_exam/{results_name}')

    bridge = Node(
        package='f1tenth_gym_ros',
        executable='gym_bridge',
        name='bridge',
        output='screen',
        parameters=[config, {'map_path': map_path, 'sim_speedup': float(speedup_str)}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        arguments=['-d', os.path.join(share, 'launch', 'chanchal.rviz')],
    )
    rviz_title = ExecuteProcess(
        cmd=['python3', os.path.join(share, 'launch', 'set_rviz_title.py'), 'chanchal'],
        output='log',
    )
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[{
            'yaml_filename': map_path + '.yaml',
            'topic': 'map',
            'frame_id': 'map',
            'use_sim_time': True,
        }],
        output='screen',
    )
    lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['map_server']}],
    )

    all_cars = [
        ('ego_racecar', 'ego_racecar.xacro', '/scan', '/drive'),
        ('opp_racecar', 'opp_racecar.xacro', '/opp_scan', '/opp_drive'),
        ('car3_racecar', 'car3_racecar.xacro', '/car3_scan', '/car3_drive'),
        ('car4_racecar', 'car4_racecar.xacro', '/car4_scan', '/car4_drive'),
    ][:num_agent]

    robot_nodes = []
    for name, xacro, _, _ in all_cars:
        robot_nodes.append(
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name=f'{name}_state_publisher',
                output='screen',
                parameters=[{'robot_description': Command(['xacro ', os.path.join(share, 'launch', xacro)])}],
                remappings=[('/robot_description', f'/{name}/robot_description')],
            )
        )

    primary = Node(
        package='controllers',
        executable='ego_fast_gap_node',
        name='primary_fast_controller',
        output='screen',
        parameters=[{'max_speed': 10.0, 'min_speed': 1.5}],
    )

    normal_nodes = []
    for name, _, scan, drive in all_cars[1:]:
        normal_nodes.append(
            Node(
                package='controllers',
                executable='multi_agent_normal_driver_node',
                name=f'{name}_normal_controller',
                output='screen',
                parameters=[{
                    'odom_topic': f'/{name}/odom',
                    'scan_topic': scan,
                    'drive_topic': drive,
                    'frame_id': f'{name}/base_link',
                    'straight_speed': 3.0,
                    'corner_speed': 2.4,
                    'lookahead': 1.5,
                }],
            )
        )

    lap_timer = Node(
        package='controllers',
        executable='lap_timer_node',
        name='primary_lap_timer',
        output='screen',
        parameters=[{
            'target_laps': 10,
            'finish_radius': 2.5,
            'minimum_lap_distance': 400.0,
            'max_lap_time': 300.0,
            'results_file': results_file,
        }],
    )

    return [rviz, rviz_title, bridge, map_server, lifecycle] + robot_nodes + [primary] + normal_nodes + [lap_timer]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('challenge', default_value='2',
                              description='1 = Static Obstacle Challenge (5 obstacles), 2 = Dynamic Overtaking (4 cars, 5m spacing)'),
        DeclareLaunchArgument('sim_speedup', default_value='1.0'),
        OpaqueFunction(function=_launch_setup),
    ])

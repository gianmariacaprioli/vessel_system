"""Start the fleet on separate routes in Viana or at the offshore turbine."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from vessel_system.gps_waypoints import waypoint_config


VEHICLES = ('tug_boat', 'nautilus', 'uuv', 'x500_1', 'x500_2')


def fleet(context):
    world = LaunchConfiguration('world').perform(context)
    viana = world == 'viana_port'
    waypoint_file = LaunchConfiguration('waypoint_file').perform(context) or waypoint_config(world)
    simulator = Path(get_package_share_directory('asv_simulator')) / 'launch'
    controls = {
        vehicle: LaunchConfiguration(f'control_{vehicle}').perform(context)
        for vehicle in VEHICLES
    }
    px4_build_dir = LaunchConfiguration('px4_build_dir').perform(context)
    def include(filename, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulator / f'{filename}.launch.py')),
            launch_arguments={'world': world, **arguments}.items(),
        )

    def enabled(vehicle, *actions):
        return GroupAction(actions, condition=IfCondition(LaunchConfiguration(f'spawn_{vehicle}')))

    def controller(executable, namespace, **parameters):
        return Node(
            package='vessel_system', executable=executable, namespace=namespace, output='screen',
            parameters=[{'use_sim_time': True, **parameters}],
        )

    def local(vehicle, *actions):
        return list(actions) if controls[vehicle] == 'local' else []

    def spawn_arguments(vehicle):
        if controls[vehicle] != 'px4':
            return {}
        return {'external_control': 'true'}

    def px4_process(vehicle):
        if controls[vehicle] != 'px4' or not px4_build_dir:
            return []
        return [Node(
            package='vessel_system', executable='px4_fleet_sitl',
            name=f'px4_sitl_{vehicle}', output='screen',
            arguments=[vehicle, '--world', world, '--build-dir', px4_build_dir],
        )]

    tug_controller = (
        controller('usv_controller', 'tug_boat', model='tug_boat',
                   waypoint_file=waypoint_file, max_speed=1.6, use_gps=False, approach_gain=0.5)
        if viana else
        controller('usv_path_manager', 'tug_boat', model='tug_boat',
                   waypoint_file=waypoint_file, entry_speed=0.95, entry_length=24.0, path_mode='continuous_path')
    )
    actions = [GroupAction([include(
        'sim', headless=LaunchConfiguration('headless'),
        start_gz_gui=LaunchConfiguration('start_gz_gui'),
        start_rviz=LaunchConfiguration('start_rviz'),
        rviz_config='fleet_viz.rviz',
        # The fleet explicitly spawns vehicles here, with different initial poses.
        **{f'spawn_{name}': 'false' for name in ('tug_boat', 'nautilus', 'uuv', 'uav')},
    )]), Node(
        package='vessel_system', executable='trajectory_visualizer',
        name='fleet_trajectory_visualizer', output='screen',
        parameters=[{
            'use_sim_time': True,
            'frame_id': world,
            'waypoint_file': waypoint_file,
            'uav_altitudes': [14.0, 19.0] if viana else [24.0, 31.0],
        }],
        condition=IfCondition(LaunchConfiguration('show_trajectories')),
    ), enabled(
        'tug_boat',
        include('spawn_tug_boat', x='34.0' if viana else '39.555',
                y='-42.0' if viana else '0.0', z='0.24',
                yaw='1.57079632679' if viana else '3.14159265359',
                **spawn_arguments('tug_boat')),
        *local('tug_boat', tug_controller,
               controller('usv_motor_mixer', 'tug_boat', model='tug_boat', preserve_surge=not viana)),
        *local('tug_boat', *([controller('usv_path_manager', 'tug_boat', model='tug_boat',
                      waypoint_file=waypoint_file, use_gps=False,
                      acceptance_radius=2.5, max_arrival_speed=1.6)] if viana else [])),
        *px4_process('tug_boat'),
    ), enabled(
        'nautilus',
        include('spawn_nautilus', x='-37.0' if viana else '-64.0',
                y='-17.0' if viana else '55.0', **spawn_arguments('nautilus')),
        *local('nautilus',
               controller('usv_controller', 'nautilus', model='nautilus_vessel', approach_gain=1.0),
               controller('usv_motor_mixer', 'nautilus', model='nautilus_vessel'),
               controller('usv_path_manager', 'nautilus', model='nautilus_vessel',
                   waypoint_file=waypoint_file, acceptance_radius=1.2, max_arrival_speed=1.4),
        ),
        *px4_process('nautilus'),
    ), enabled(
        'uuv',
        include('spawn_uuv', x='0.0' if viana else '65.0',
                y='-18.0' if viana else '-20.0', z='-2.5',
                yaw='0.62831853072' if viana else '1.57079632679', **spawn_arguments('uuv')),
        *local('uuv', controller('uuv_controller', 'uuv_bluerov2_heavy', start_mode='waypoint',
                   waypoint_file=waypoint_file, max_forward_speed=0.70, max_yaw_rate=0.40,
                   surge_gain=0.65, yaw_rate_gain=0.30)),
        *px4_process('uuv'),
    )]
    # Both X500s start on separate spots on the A36's open aft deck.
    for index, (deck_x, altitude) in enumerate(
            (('-14.0', 14.0), ('-7.0', 19.0)) if viana else
            (('-14.0', 24.0), ('-7.0', 31.0)), 1):
        vehicle = f'x500_{index}'
        actions.append(enabled(
            vehicle,
            include('spawn_uav', vehicle_name=vehicle, x=deck_x,
                    y='40.0' if viana else '70.0', z='0.65', **spawn_arguments(vehicle)),
            *local(vehicle, controller('uav_controller', vehicle, vehicle_name=vehicle,
                       waypoint_file=waypoint_file, use_odometry=True,
                       takeoff_altitude=altitude, takeoff_delay=float(index),
                       return_to_takeoff=True, position_tolerance=1.0,
                       max_horizontal_velocity=2.2)),
            *px4_process(vehicle),
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', choices=['viana_port', 'ocean_world']),
        DeclareLaunchArgument('waypoint_file', default_value=''),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('start_gz_gui', default_value='true'),
        DeclareLaunchArgument('start_rviz', default_value='false'),
        DeclareLaunchArgument('show_trajectories', default_value='true'),
        *[DeclareLaunchArgument(f'spawn_{name}', default_value='true') for name in VEHICLES],
        *[DeclareLaunchArgument(f'control_{name}', default_value='local', choices=['local', 'px4'])
          for name in VEHICLES],
        DeclareLaunchArgument(
            'px4_build_dir', default_value='',
            description='PX4 SITL build directory. Leave empty when PX4 is started separately.',
        ),
        OpaqueFunction(function=fleet),
    ])

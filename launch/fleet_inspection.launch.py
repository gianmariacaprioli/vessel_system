"""Start the fleet on separate routes in Viana or at the offshore turbine."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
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

    def include(filename, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulator / f'{filename}.launch.py')),
            launch_arguments={'world': world, **arguments}.items(),
        )

    countdown = float(LaunchConfiguration('countdown').perform(context))
    if not math.isfinite(countdown) or countdown < 0:
        raise ValueError('countdown must be a finite nonnegative number')
    missions = []
    expected = ['a36_ocean_infinity', 'water_plane',
                'durius' if viana else 'floating_windturbine']
    expected.append('viana_port_terrain' if viana else 'ocean_depths')

    def enabled(vehicle, spawn, *controllers):
        condition = IfCondition(LaunchConfiguration(f'spawn_{vehicle}'))
        if condition.evaluate(context):
            expected.append({'nautilus': 'nautilus_vessel', 'uuv': 'uuv_bluerov2_heavy'}.get(vehicle, vehicle))
            missions.extend(controllers)
        return GroupAction([spawn] if spawn else [], condition=condition)

    def controller(executable, namespace, **parameters):
        return Node(
            package='vessel_system', executable=executable, namespace=namespace, output='screen',
            parameters=[{'use_sim_time': True, **parameters}],
        )

    tug_controller = (
        controller('usv_controller', 'tug_boat', model='tug_boat',
                   waypoint_file=waypoint_file, max_speed=1.6, use_gps=False,
                   approach_gain=0.5, waypoint_tolerance=1.5)
        if viana else
        controller('usv_path_manager', 'tug_boat', model='tug_boat',
                   waypoint_file=waypoint_file, speed=0.60, entry_speed=0.45,
                   entry_length=24.0, lookahead=2.5, path_mode='continuous_path')
    )
    actions = [GroupAction([include(
        'sim', headless=LaunchConfiguration('headless'),
        start_gz_gui=LaunchConfiguration('start_gz_gui'),
        start_rviz=LaunchConfiguration('start_rviz'),
        rviz_config='fleet_viz.rviz' if viana else 'ocean_fleet_viz.rviz',
        camera_director=LaunchConfiguration('camera_director'),
        # DURIUS and the turbine are already in their worlds; create the other scene models.
        spawn_scene='true', spawn_durius='false',
        **{f'spawn_{name}': 'false' for name in ('tug_boat', 'nautilus', 'uuv', 'uav')},
    )]), Node(
        package='vessel_system', executable='trajectory_visualizer',
        name='fleet_trajectory_visualizer', output='screen',
        parameters=[{
            'use_sim_time': True,
            'frame_id': world,
            'waypoint_file': waypoint_file,
            'vehicles': [name for name in VEHICLES
                         if IfCondition(LaunchConfiguration(f'spawn_{name}')).evaluate(context)],
            'uav_altitudes': [14.0, 19.0] if viana else [55.0, 15.0],
        }],
        condition=IfCondition(LaunchConfiguration('show_trajectories')),
    ), enabled(
        'tug_boat',
        include('spawn_tug_boat', x='34.0' if viana else '39.555',
                y='-42.0' if viana else '0.0', z='0.24',
                yaw='1.57079632679' if viana else '3.14159265359'),
        tug_controller,
        controller('usv_motor_mixer', 'tug_boat', model='tug_boat', preserve_surge=not viana),
        *([controller('usv_path_manager', 'tug_boat', model='tug_boat',
                      waypoint_file=waypoint_file, use_gps=False,
                      acceptance_radius=2.5, max_arrival_speed=1.6)] if viana else []),
    ), enabled(
        'nautilus',
        include('spawn_nautilus', x='-37.0' if viana else '-42.32',
                nautilus_perception=LaunchConfiguration('nautilus_perception'),
                y='-17.0' if viana else '0.0', yaw='0.0' if viana else '-1.57079632679'),
        controller('usv_controller', 'nautilus', model='nautilus_vessel', approach_gain=1.0,
                   max_speed=1.25 if viana else 0.85),
        controller('usv_motor_mixer', 'nautilus', model='nautilus_vessel'),
        controller('usv_path_manager', 'nautilus', model='nautilus_vessel',
                   waypoint_file=waypoint_file, acceptance_radius=1.2, max_arrival_speed=1.4),
    ), enabled(
        'uuv',
        include('spawn_uuv', x='0.0' if viana else '39.555',
                y='-18.0' if viana else '0.0', z='-2.5' if viana else '-6.0',
                yaw='0.62831853072' if viana else '3.14159265359'),
        controller('uuv_controller', 'uuv_bluerov2_heavy', start_mode='waypoint',
                   waypoint_file=waypoint_file, max_forward_speed=0.70, max_yaw_rate=0.40,
                   surge_gain=0.65, yaw_rate_gain=0.30),
    )]
    # Both X500s start on separate spots on the A36's open aft deck.
    for index, (deck_x, altitude) in enumerate(
            (('-14.0', 14.0), ('-7.0', 19.0)) if viana else
            (('-14.0', 55.0), ('-7.0', 15.0)), 1):
        vehicle = f'x500_{index}'
        inspect_blades = not viana and index == 1
        actions.append(enabled(
            vehicle,
            include('spawn_uav', vehicle_name=vehicle, x=deck_x,
                    y='40.0' if viana else '70.0', z='0.65'),
            controller('uav_controller', vehicle, vehicle_name=vehicle,
                       waypoint_file=waypoint_file, use_odometry=True,
                       takeoff_altitude=altitude, takeoff_delay=float(index),
                       return_to_takeoff=True, land_on_return=True,
                       position_tolerance=0.35 if inspect_blades else 1.0,
                       altitude_tolerance=0.30 if inspect_blades else 0.5,
                       track_3d_segments=inspect_blades,
                       segment_lookahead=3.4 if inspect_blades else 2.0,
                       max_vertical_velocity=1.65 if inspect_blades else 1.0,
                       max_horizontal_velocity=2.2 if viana or inspect_blades else 1.6),
        ))
    if missions:
        gate = ExecuteProcess(
            cmd=['bash', '-c', """
                delay=$1
                shift
                deadline=$((SECONDS + 60))
                while (( SECONDS < deadline )); do
                    models=$(timeout 3 gz model --list)
                    ready=true
                    for model in "$@"; do
                        if ! grep -Fxq "    - $model" <<< "$models"; then
                            ready=false
                            break
                        fi
                    done
                    if [[ "$ready" == true ]]; then
                        echo "Fleet ready. Mission starts in $delay seconds."
                        if [[ "$delay" != 0 && "$delay" != 0.0 ]]; then sleep "$delay"; fi
                        exit 0
                    fi
                    sleep 0.5
                done
                echo 'Timed out waiting for fleet models; missions were not started.' >&2
                exit 1
            """, 'fleet-countdown', str(countdown), *expected],
            name='fleet_countdown',
            output='screen',
        )

        def start_missions(event, launch_context):
            if event.returncode == 0 and not launch_context.is_shutdown:
                return missions
            return []

        actions.extend([RegisterEventHandler(OnProcessExit(
            target_action=gate, on_exit=start_missions)), gate])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', choices=['viana_port', 'ocean_world']),
        DeclareLaunchArgument('waypoint_file', default_value=''),
        DeclareLaunchArgument('countdown', default_value='0',
                              description='Wall seconds from fleet spawn to controller startup.'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('start_gz_gui', default_value='true'),
        DeclareLaunchArgument('start_rviz', default_value='false'),
        DeclareLaunchArgument('show_trajectories', default_value='true'),
        DeclareLaunchArgument('nautilus_perception', default_value='false'),
        DeclareLaunchArgument('camera_director', default_value='true',
                              description='Rotate the Gazebo camera through fleet views.'),
        # Set spawn_tug_boat to true to restore its spawn, sensors, controllers and route.
        *[DeclareLaunchArgument(f'spawn_{name}', default_value='false' if name == 'tug_boat' else 'true')
          for name in VEHICLES],
        OpaqueFunction(function=fleet),
    ])

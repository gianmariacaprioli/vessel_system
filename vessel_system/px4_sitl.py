"""Configure the native PX4 Gazebo bridge for a vehicle in the fleet."""

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time


# Gazebo entity, ROS namespace, PX4 airframe, unique SITL instance.
VEHICLES = {
    'tug_boat': ('tug_boat', 'tug_boat', 50000, 0),
    'nautilus': ('nautilus_vessel', 'nautilus', 50000, 1),
    'uuv': ('uuv_bluerov2_heavy', 'uuv_bluerov2_heavy', 60002, 2),
    'x500_1': ('x500_1', 'x500_1', 4001, 3),
    'x500_2': ('x500_2', 'x500_2', 4001, 4),
    'x500': ('x500', 'x500', 4001, 3),
}

def sitl_environment(vehicle, world):
    entity, namespace, airframe, _ = VEHICLES[vehicle]
    env = {
        'PX4_SYS_AUTOSTART': str(airframe),
        'PX4_SIM_MODEL': '',
        'PX4_SIMULATOR': 'gz',
        'PX4_GZ_STANDALONE': '1',
        'PX4_GZ_WORLD': world,
        'PX4_GZ_MODEL_NAME': entity,
        'PX4_UXRCE_DDS_NS': namespace,
    }
    if vehicle not in MARINE_MODELS:
        return env
    # PX4 Rover Motor 1 = starboard, Motor 2 = port. The Gazebo model
    # orders the two entries port then starboard.
    functions = (102, 101) if vehicle != 'uuv' else tuple(range(101, 109))
    params = {'SIM_GZ_EN': 1, 'SIM_GZ_EN_IMU': 1, 'SIM_GZ_EN_MAG': 1,
              'SIM_GZ_EC_SIGNED': 0, 'SIM_GZ_EN_BARO': 0}
    for index in range(1, 17):
        params[f'SIM_GZ_EC_FUNC{index}'] = functions[index - 1] if index <= len(functions) else 0
    for index in range(1, len(functions) + 1):
        for suffix, value in (('MIN', 100), ('MAX', 900), ('DIS', 500), ('FAIL', 500)):
            params[f'SIM_GZ_EC_{suffix}{index}'] = value
    if vehicle == 'uuv':
        # Use the simulated pose as external odometry. A submerged vehicle
        # cannot use the Gazebo GNSS or an air pressure sensor for navigation.
        params.update(SIM_GZ_EN_ODOM=1, SIM_GZ_EN_GPS=0, SENS_BOARD_ROT=0,
                      EKF2_GPS_CTRL=0, EKF2_EV_CTRL=15, EKF2_HGT_REF=3,
                      EKF2_EV_DELAY=0, ATT_EXT_HDG_M=0, UXRCE_DDS_AG_IP=2130706433,
                      CA_R_REV=255)
    else:
        params.update(SIM_GZ_EN_GPS=1, SIM_GZ_WH_FUNC1=0, SIM_GZ_WH_FUNC2=0, CA_R_REV=3)
    env.update({f'PX4_PARAM_{name}': str(value) for name, value in params.items()})
    return env


def run_sitl(vehicle, world, build_dir, instance):
    binary = build_dir / 'bin' / 'px4'
    etc = build_dir / 'etc'
    if not os.access(binary, os.X_OK) or not (etc / 'init.d-posix' / 'rcS').is_file():
        raise ValueError(f'Expected a built PX4 SITL tree at {build_dir} with bin/px4 and etc')
    _, namespace, airframe, _ = VEHICLES[vehicle]
    existing = list((etc / 'init.d-posix' / 'airframes').glob(f'{airframe}_*'))
    fallback = etc / 'init.d' / 'airframes' / '60002_uuv_bluerov2_heavy'
    if not existing and (vehicle != 'uuv' or not fallback.is_file()):
        raise ValueError(
            f'PX4 build at {build_dir} does not contain airframe {airframe}. '
            'For BlueROV2 use a SITL build with CONFIG_MODULES_UUV_ATT_CONTROL enabled.')
    command = ['gz', 'topic', '-l']
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        topics = subprocess.run(command, capture_output=True, text=True, timeout=4).stdout.splitlines()
        if f'/world/{world}/clock' in topics and f'/{namespace}/odometry' in topics:
            break
        time.sleep(0.5)
    else:
        raise ValueError(f'{namespace} not found in Gazebo world {world}; check GZ_PARTITION')

    # Keep writable state separate from the PX4 build and from other instances.
    run_dir = Path(tempfile.mkdtemp(prefix=f'px4-{namespace}-'))
    if not existing:
        etc_overlay = run_dir / 'etc'
        shutil.copytree(etc, etc_overlay)
        overlay_airframes = etc_overlay / 'init.d-posix' / 'airframes'
        overlay_airframes.mkdir(exist_ok=True)
        shutil.copyfile(fallback, overlay_airframes / fallback.name)
    print(f'PX4 instance {instance} for {namespace}. State and logs: {run_dir}', flush=True)
    env = {**os.environ, **sitl_environment(vehicle, world)}
    command = [str(binary), '-i', str(instance), '-w', str(run_dir)]
    if not os.isatty(0):
        command.append('-d')
    os.execve(binary, [*command, str(etc)], env)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('vehicle', choices=VEHICLES)
    parser.add_argument(
        '--world', required=True,
        help='Gazebo world name. It is intentionally unrestricted so the runner can be reused by future launches.',
    )
    parser.add_argument('--build-dir', type=Path, required=True)
    parser.add_argument('--instance', type=int)
    args = parser.parse_args()
    instance = VEHICLES[args.vehicle][3] if args.instance is None else args.instance
    if instance < 0:
        parser.error('--instance must be nonnegative')
    try:
        run_sitl(args.vehicle, args.world, args.build_dir.resolve(), instance)
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        parser.exit(1, f'{exc}\n')

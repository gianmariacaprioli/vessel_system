# PX4 SITL integration

This guide explains how selected vehicles are handed from the local ROS 2 controllers to PX4 SITL. The integration is not tied to Viana: the common fleet launch provides the control arguments, and the runner accepts any Gazebo world name.

## Architecture

Gazebo provides simulated time, dynamics and sensor data. One PX4 SITL process is used for each PX4-controlled vehicle. PX4 reads native Gazebo sensor topics and publishes actuator commands through Gazebo Transport. QGroundControl communicates separately with PX4 over MAVLink/UDP; it does not read ROS 2 topics directly.

```text
QGroundControl -- MAVLink/UDP --> PX4 SITL
                                      |
                                Gazebo Transport
                                      |
                                      v
                             Gazebo vehicle model
```

The local and PX4 paths are mutually exclusive per vehicle. Selecting PX4 disables that vehicle's ROS 2 waypoint controller and motor bridge, while other vehicles in the same scene may remain under local control.

## Prerequisites

The runner expects a compiled PX4 SITL tree containing `bin/px4` and `etc/init.d-posix/rcS`:

```bash
build=/opt/PX4-Autopilot/build/px4_sitl_default
test -x "$build/bin/px4"
test -f "$build/etc/init.d-posix/rcS"
```

The X500 uses airframe 4001. The tug boat and Nautilus use rover airframe 50000. The BlueROV2 Heavy uses airframe 60002 and requires a build with `CONFIG_MODULES_UUV_ATT_CONTROL=y`. Reusing an existing compatible build is normally simpler than rebuilding PX4 for every session.

## Starting Gazebo and PX4 together

After building the ROS 2 workspace, choose the controller independently for each vehicle:

```bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash

ros2 launch vessel_system viana_fleet.launch.py \
  control_nautilus:=px4 control_tug_boat:=px4 control_x500_1:=px4 \
  px4_build_dir:=/opt/PX4-Autopilot/build/px4_sitl_default
```

`px4_build_dir` starts one SITL process for every vehicle selected with `control_<vehicle>:=px4`. Every control argument defaults to `local`, so existing launches continue to work without PX4. The offshore launch uses the same mechanism:

```bash
ros2 launch vessel_system windturbine_fleet.launch.py \
  control_uuv:=px4 control_x500_1:=px4 px4_build_dir:="$build"
```

The common runner does not restrict `--world` to a fixed list. A future launch can reuse it when it spawns a supported entity name and provides the required native Gazebo sensors.

## Starting PX4 separately

Omit `px4_build_dir` from the fleet launch, then start each selected instance in another terminal or container:

```bash
ros2 run vessel_system px4_fleet_sitl nautilus \
  --world viana_port --build-dir "$build"

ros2 run vessel_system px4_fleet_sitl x500_1 \
  --world viana_port --build-dir "$build"
```

Use `--instance N` only to override the default unique instance number. The runner waits for the selected world's clock and the target model's odometry before executing PX4.

| Runner name | Gazebo entity | DDS namespace | Airframe | Instance |
| --- | --- | --- | ---: | ---: |
| `tug_boat` | `tug_boat` | `/tug_boat` | 50000 | 0 |
| `nautilus` | `nautilus_vessel` | `/nautilus` | 50000 | 1 |
| `uuv` | `uuv_bluerov2_heavy` | `/uuv_bluerov2_heavy` | 60002 | 2 |
| `x500_1` | `x500_1` | `/x500_1` | 4001 | 3 |
| `x500_2` | `x500_2` | `/x500_2` | 4001 | 4 |

## Separate Docker containers

Gazebo and PX4 must share a Gazebo Transport session. Both development containers use host networking. Start every related process with identical values:

```bash
export GZ_PARTITION=inspection_01
export GZ_IP=127.0.0.1
```

The launch and runner inherit these variables; they do not require manual PX4-specific exports. A host wrapper may set them automatically before `docker exec`. The Gazebo server, every PX4 instance and any detached Gazebo GUI must inherit the same pair. `ROS_DOMAIN_ID` may isolate ROS 2 traffic, but it does not establish the PX4-to-Gazebo link.

If the runner is installed only in the simulator container, install `vessel_system` in the PX4 container or copy `vessel_system/px4_sitl.py` there. The path passed to `--build-dir` must exist inside the container that executes the runner. Confirm transport discovery before starting SITL:

```bash
gz topic -l | grep -E 'clock|odometry'
```

## What the runner configures

For every process, `px4_sitl.py` sets `PX4_SYS_AUTOSTART`, `PX4_SIMULATOR=gz`, `PX4_GZ_STANDALONE=1`, `PX4_GZ_WORLD`, `PX4_GZ_MODEL_NAME` and a vehicle-specific `PX4_UXRCE_DDS_NS`. It creates a separate temporary working directory so instances cannot overwrite one another's logs or parameters.

Each marine model uses one permanent SDF for both control paths. Every `GenericMotorModel` subscribes to two distinct Gazebo topics: a signed local input and the standard PX4 ESC input. The launch exposes only the selected source, which avoids ambiguous value-based detection and prevents local and PX4 controllers from commanding the same motor simultaneously. ESC values 100--900 are converted to the simulator's signed range, with 500 as neutral. A 0.5 s simulated-time timeout returns thrust to zero when PX4 commands stop.

The UUV uses simulated odometry rather than GNSS as its submerged position and depth reference. Its permanent SDF publishes `OdometryWithCovariance`, and the runner configures the estimator inputs. These settings provide a usable SITL model; they are not experimental validation against the real vehicle.

## QGroundControl

Start QGroundControl after the SITL processes. Its default UDP autoconnection normally listens on port 14550. Each instance needs a distinct identity so all vehicles can appear simultaneously. If no vehicle appears, inspect **Application Settings > Comm Links**, verify UDP autoconnection and check whether another application occupies the port.

The YAML waypoint missions in this repository apply only to locally controlled vehicles. PX4-controlled vehicles require PX4 mission items, Offboard setpoints or QGroundControl commands.

## Troubleshooting

- No world clock in the PX4 container: check host networking and matching `GZ_PARTITION`/`GZ_IP`.
- Clock visible but model missing: check `spawn_<vehicle>`, the Gazebo entity name and `--world`.
- Sensors visible but no thrust: confirm `control_<vehicle>:=px4`, ESC mapping and disabled local motor bridge.
- PX4 connects but QGroundControl does not: check UDP port 14550 and system identities.
- Arming is rejected: read the PX4 preflight message and verify that the airframe matches the model's sensors.

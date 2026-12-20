# hiwonder2: ROS 2 workspace

| | |
|---|---|
| Robot | Hiwonder MentorPi mecanum |
| Address | 192.168.0.197 |
| ROS 2 runs | Docker container `hiwonder_1` |
| System | Ubuntu 22.04.5 LTS aarch64 kernel 6.8.0-1064-raspi ROS_DISTRO=humble |
| Copied on | 2026-12-20 |

This is a copy of the code and settings on the robot. The laptop does not build it (`COLCON_IGNORE`).

**Docker image:** [`rohithmeti2005/amr-fleet:hiwonder2`](https://hub.docker.com/r/rohithmeti2005/amr-fleet/tags?name=hiwonder2). See the [main README](../README.md) for how to run it.

The addresses below are from our own network. `scripts/vda5050/...` belongs to our fleet manager, which is in a separate repository.

## Log in

| | |
|---|---|
| User | `hiwonder1` |
| Password | ask the robot owner |
| IP address | `192.168.0.197` |
| MAC address | `88:a2:9e:d9:98:06` |
| Wi-Fi network | `fleet` |

```bash
ssh hiwonder1@192.168.0.197
docker start hiwonder_1          # if the container is not running
docker exec -it hiwonder_1 bash     # ROS 2 is inside the container
```

The fleet scripts find the robot by its MAC address, so they still work if its IP changes.

To look at ROS topics on the robot, use the same settings as the fleet:

```bash
source /opt/ros/humble/setup.bash && source /home/ros2_hiwonder/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0
export CYCLONEDDS_URI=file:///root/vda5050_ws/cyclonedds_localhost.xml
ros2 topic list
```

## Start and stop

Use the dashboard, or from the laptop:

```bash
cd ~/ros2_fleet/scripts/vda5050
./Fleet_VDA_map2.sh start  --robots hiwonder2
./Fleet_VDA_map2.sh status --robots hiwonder2
./Fleet_VDA_map2.sh stop   --robots hiwonder2
```

By hand, on the robot, in two terminals: `ros2 launch hiwonder_controller mecanum_bringup.launch.py`, then `ros2 launch /home/ros2_hiwonder/map2_tmp/hiwonder_navigation/launch/navigation_mecanum.launch.py`.

Logs on the robot: `/home/ros2_hiwonder/vda_logs/` (`hw` drivers, `nav` navigation, `vda5050` link to the laptop).

## Settings to know

| Setting | Value |
|---|---|
| Top speed | 0.40 m/s forward, 0.30 m/s sideways |
| Goal tolerance | 0.20 m; any heading is accepted |
| Start position (dock, Map 2) | x -1.7442, y 0.3927, yaw -0.3398 |
| Robot radius / inflation | 0.16 m / 0.30 m |

| What | File (in `ros2_hiwonder/`) |
|---|---|
| Nav2 controller | `map2_tmp/hiwonder_navigation/config/nav2_controller_mppi_mecanum.yaml` |
| Nav2 general | `map2_tmp/hiwonder_navigation/config/nav2_params_mecanum.yaml` |
| Heading lock | `map2_tmp/heading_hold.py` |
| Map | `map2_tmp/hiwonder_navigation/maps/momap_cleaned.yaml` |
| Link to the laptop: broker, topics | `../vda5050_ws/src/fleet_vda5050_robot/config/hiwonder2.yaml` |

Files ending in `.bak_...` are older versions kept before a change.

## Known issues

- **It never turns on purpose.** It drives sideways and `heading_hold.py` keeps it at -19.5 degrees. Do not set a turning speed or a tight heading tolerance, or it will never finish a goal.
- The login user is `hiwonder1` on this robot too. That is not a mistake.
- Battery was down to 16 % on 2026-12-20. Charge it before a demo.
- Its container stops when the robot is restarted. Starting the robot from the dashboard starts it again.

## What is here

| Folder | On the robot | What it is |
|---|---|---|
| `ros2_hiwonder/` | `/home/ros2_hiwonder` | drivers, robot model, Nav2 settings, maps |
| `ros2_hiwonder/map2_tmp/` | `/home/ros2_hiwonder/map2_tmp` | Nav2 launch, settings and map used for Map 2 |
| `vda5050_ws/` | `/root/vda5050_ws` | VDA 5050 node that talks to the fleet manager |
| `system/` | | installed ROS and Python packages, USB rules, container settings |

Packages in `ros2_hiwonder/src`: `base_bringup`, `hiwonder_navigation`, `hiwonder_slam`.

## Put it back on a robot

1. Install Ubuntu 22.04 and ROS 2 Humble in the container, then the packages in `system/ros_packages.txt`.
2. Copy `ros2_hiwonder/` to `/home/ros2_hiwonder` and `vda5050_ws/` to `/root/vda5050_ws`.
3. Build:
   ```bash
   source /opt/ros/humble/setup.bash
   cd /home/ros2_hiwonder && rosdep install --from-paths src --ignore-src -y && colcon build --symlink-install
   cd /root/vda5050_ws && colcon build --symlink-install
   ```
4. Add the USB rules from `system/udev_rules.txt` on the robot itself, so the lidar and motor board get the right names.
5. Start it from the laptop: `scripts/vda5050/Fleet_VDA_map2.sh start --robots hiwonder2`.

The container image is not stored here; only its settings are.

## Where the third-party packages came from

| Package | Source | Commit | Files changed on the robot |
|---|---|---|---|
| `base_bringup/ldlidar_stl_ros2` | https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2.git | `bf668a8` | 1 |

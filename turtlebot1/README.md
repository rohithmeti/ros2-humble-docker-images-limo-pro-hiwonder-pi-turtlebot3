# turtlebot1: ROS 2 workspace

| | |
|---|---|
| Robot | TurtleBot3 Burger |
| Address | 192.168.0.246 |
| ROS 2 runs | Docker container `turtlebot3_core` |
| System | Ubuntu 22.04.5 LTS aarch64 kernel 6.8.0-1065-raspi ROS_DISTRO=humble |
| Copied on | 2026-12-20 |

This is a copy of the code and settings on the robot. The laptop does not build it (`COLCON_IGNORE`).

**Docker image:** [`rohithmeti2005/amr-fleet:turtlebot1`](https://hub.docker.com/r/rohithmeti2005/amr-fleet/tags?name=turtlebot1). See the [main README](../README.md) for how to run it.

The addresses below are from our own network. `scripts/vda5050/...` belongs to our fleet manager, which is in a separate repository.

## Log in

| | |
|---|---|
| User | `rohith` |
| Password | ask the robot owner |
| IP address | `192.168.0.246` |
| MAC address | `88:a2:9e:05:eb:f8` |
| Wi-Fi network | `fleet` |

```bash
ssh owner@example.com
docker start turtlebot3_core          # if the container is not running
docker exec -it turtlebot3_core bash     # ROS 2 is inside the container
```

The fleet scripts find the robot by its MAC address, so they still work if its IP changes.

To look at ROS topics on the robot, use the same settings as the fleet:

```bash
source /opt/ros/humble/setup.bash && source /root/turtlebot3_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0
export CYCLONEDDS_URI=file:///root/vda5050_ws/cyclonedds_localhost.xml
ros2 topic list
```

## Start and stop

Use the dashboard, or from the laptop:

```bash
cd ~/ros2_fleet/scripts/vda5050
./Fleet_VDA_map2.sh start  --robots turtlebot1
./Fleet_VDA_map2.sh status --robots turtlebot1
./Fleet_VDA_map2.sh stop   --robots turtlebot1
```

By hand, on the robot, in two terminals: `ros2 launch turtlebot3_bringup turtlebot1_start.launch.py`, then `ros2 launch /root/turtlebot3_ws/map2_tmp/turtlebot1_navigation_map2.launch.py`.

Logs on the robot: `/root/turtlebot3_ws/vda_logs/` (`hw` drivers, `nav` navigation, `vda5050` link to the laptop).

## Settings to know

| Setting | Value |
|---|---|
| Top speed | 0.22 m/s |
| Goal tolerance | 0.10 m, 0.6 rad (tighter than the others) |
| Start position (dock, Map 2) | x -2.3035, y 0.6104, yaw -1.99 |
| Robot radius / inflation | 0.105 m / 0.30 m |

| What | File (in `turtlebot3_ws/`) |
|---|---|
| Nav2 settings | `map2_tmp/turtlebot1_map2.yaml` |
| Map | `map2_tmp/momap_cleaned.yaml` |
| Link to the laptop: broker, topics | `../vda5050_ws/src/fleet_vda5050_robot/config/turtlebot1.yaml` |

Files ending in `.bak_...` are older versions kept before a change.

## Known issues

- It connects on **2.4 GHz** (channel 6). The other robots use 5 GHz, which is faster.
- Set `TURTLEBOT3_MODEL=burger LDS_MODEL=LDS-02` when starting by hand. The fleet scripts already do.
- It has not taken part in the Map 2 fleet tests yet.

## What is here

| Folder | On the robot | What it is |
|---|---|---|
| `turtlebot3_ws/` | `/root/turtlebot3_ws` | drivers, robot model, Nav2 settings, maps |
| `turtlebot3_ws/map2_tmp/` | `/root/turtlebot3_ws/map2_tmp` | Nav2 launch, settings and map used for Map 2 |
| `vda5050_ws/` | `/root/vda5050_ws` | VDA 5050 node that talks to the fleet manager |
| `system/` | | installed ROS and Python packages, USB rules, container settings |

Packages in `turtlebot3_ws/src`: `turtlebot3`.

## Put it back on a robot

1. Install Ubuntu 22.04 and ROS 2 Humble in the container, then the packages in `system/ros_packages.txt`.
2. Copy `turtlebot3_ws/` to `/root/turtlebot3_ws` and `vda5050_ws/` to `/root/vda5050_ws`.
3. Build:
   ```bash
   source /opt/ros/humble/setup.bash
   cd /root/turtlebot3_ws && rosdep install --from-paths src --ignore-src -y && colcon build --symlink-install
   cd /root/vda5050_ws && colcon build --symlink-install
   ```
4. Add the USB rules from `system/udev_rules.txt` on the robot itself, so the lidar and motor board get the right names.
5. Start it from the laptop: `scripts/vda5050/Fleet_VDA_map2.sh start --robots turtlebot1`.

The container image is not stored here; only its settings are.

## Where the third-party packages came from

| Package | Source | Commit | Files changed on the robot |
|---|---|---|---|
| `turtlebot3` | https://github.com/ROBOTIS-GIT/turtlebot3.git | `90a68bd` | 13 |

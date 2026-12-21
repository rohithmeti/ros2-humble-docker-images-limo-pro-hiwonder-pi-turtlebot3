# ROS 2 Humble Docker images: AgileX Limo Pro, Hiwonder MentorPi and TurtleBot3

Ready-to-run **ROS 2 Humble** Docker images and full workspaces for the **AgileX Limo Pro**, **Hiwonder MentorPi (mecanum)** and
**TurtleBot3 Burger**. They come from five working robots that drive as one fleet.

- **Docker Hub:** [`rohithmeti2005/amr-fleet`](https://hub.docker.com/r/rohithmeti2005/amr-fleet)
- **Processor:** ARM64 only (NVIDIA Jetson, Raspberry Pi 5). They do not run on a normal PC without emulation.
- **Date:** 2026-12-20

## Docker images

| Robot | Pull command | Download |
|---|---|---|
| [AgileX Limo Pro](https://hub.docker.com/r/rohithmeti2005/amr-fleet/tags?name=limo1) | `docker pull rohithmeti2005/amr-fleet:limo1` | 4.0 GB |
| [Hiwonder MentorPi](https://hub.docker.com/r/rohithmeti2005/amr-fleet/tags?name=hiwonder1) | `docker pull rohithmeti2005/amr-fleet:hiwonder1` | 2.6 GB |
| [Hiwonder MentorPi, sideways driving](https://hub.docker.com/r/rohithmeti2005/amr-fleet/tags?name=hiwonder2) | `docker pull rohithmeti2005/amr-fleet:hiwonder2` | 2.6 GB |
| [TurtleBot3 Burger](https://hub.docker.com/r/rohithmeti2005/amr-fleet/tags?name=turtlebot1) | `docker pull rohithmeti2005/amr-fleet:turtlebot1` | 2.8 GB |

**Which Hiwonder image?** Both are for the same robot. Take `hiwonder1`. Choose `hiwonder2` only if you want the robot to drive
sideways at a fixed heading. Each holds the calibration of its own robot, so calibrate yours.

**limo2 has no image.** Its ROS 2 runs directly on the robot. Its code is in [`limo2/`](limo2/).

Each image has ROS 2 Humble, the robot's drivers, Nav2 settings and maps, already built.

## What is in this repository

| Folder | What it is |
|---|---|
| [`limo1/`](limo1/README.md) | Limo Pro workspace: base, two lidars, Nav2 |
| [`limo2/`](limo2/README.md) | Limo Pro workspace with AprilTag shelf docking and a screw jack. See the [jack and docking guide](limo2/JACK_AND_DOCKING.md) |
| [`hiwonder1/`](hiwonder1/README.md), [`hiwonder2/`](hiwonder2/README.md) | Hiwonder MentorPi workspaces |
| [`turtlebot1/`](turtlebot1/README.md) | TurtleBot3 Burger workspace |
| `src/`, `YDLidar-SDK-1119/` | the first version of the Limo workspace, kept for reference. Use `limo1/` instead |

You need this code only to read it, change it or build without Docker. The images already contain it.

---

## 1. Install Docker on the robot

```bash
uname -m            # must print aarch64
df -h /             # have at least 25 GB free for the Limo image, 15 GB for the others
curl -fsSL https://get.docker.com | sh
sudo usermod -aG docker $USER && newgrp docker
docker run --rm hello-world
```

**Limo (Jetson) only**, if you want to use the GPU inside the container:

```bash
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | \
  sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -fsSL https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
  sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
  sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt update && sudo apt install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker
```

## 2. Create the container (once)

**Limo Pro**
```bash
docker run -dit --name limo1_humble --privileged --net=host -v /dev:/dev \
  -v /usr/lib/aarch64-linux-gnu/tegra:/usr/lib/aarch64-linux-gnu/tegra:ro \
  -v /usr/local/cuda:/usr/local/cuda:ro \
  rohithmeti2005/amr-fleet:limo1
```

**Hiwonder MentorPi**
```bash
docker run -dit --name hiwonder_1 --privileged --net=host -v /dev:/dev rohithmeti2005/amr-fleet:hiwonder1
```

**TurtleBot3 Burger**
```bash
docker run -dit --name turtlebot3_core --privileged --net=host -v /dev:/dev rohithmeti2005/amr-fleet:turtlebot1
```

## 3. Start the robot

Open the container, then start the drivers:

| Robot | Open | Start the drivers |
|---|---|---|
| Limo | `docker exec -it limo1_humble bash` | `source /workspace/install/setup.bash`<br>`ros2 launch limo_bringup limo_start.launch.py` |
| Hiwonder | `docker exec -it hiwonder_1 bash` | `export MACHINE_TYPE=MentorPi_Mecanum LIDAR_TYPE=LD19 need_compile=True`<br>`source /home/ros2_hiwonder/install/setup.bash`<br>`ros2 launch hiwonder_controller hiwonder1_start.launch.py` |
| TurtleBot3 | `docker exec -it turtlebot3_core bash` | `export TURTLEBOT3_MODEL=burger LDS_MODEL=LDS-02`<br>`source /root/turtlebot3_ws/install/setup.bash`<br>`ros2 launch turtlebot3_bringup turtlebot1_start.launch.py` |

For the `hiwonder2` image, use `mecanum_bringup.launch.py` instead.

**Drive it with the keyboard.** In a second terminal, open the container again, source ROS 2, and put your robot's name in the topic:

```bash
source /opt/ros/humble/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/limo1/cmd_vel
```

Use `/hiwonder1/cmd_vel` or `/turtlebot1/cmd_vel` for the others. Lift the wheels off the ground the first time.

Next time, after a restart of the robot: `docker start <container name>`, then open it as above.

## 4. Set your own addresses

The images have no private addresses in them. Where a fleet computer's address belongs, they say `LAPTOP_IP`. You need this only to
connect the robot to a fleet manager. Inside the container, with your computer's address:

```bash
grep -rlI --exclude-dir=.cargo LAPTOP_IP /root /workspace /home 2>/dev/null | xargs -r sed -i 's/LAPTOP_IP/192.168.1.10/g'
```

Command histories, logs, login keys and passwords were removed too. If you run an SSH server inside the Limo container, create new
keys first with `ssh-keygen -A`.

## 5. Use your own map

The Nav2 settings point to maps of our building. Make your own with SLAM, save it, and give it to the navigation launch file with
`map:=/path/to/your_map.yaml`. Each robot's README lists its navigation launch file and settings.

## Devices

| Robot | Part | Device |
|---|---|---|
| Limo (limo1) | drive base | `/dev/ttyTHS0` |
| Limo | lidars | `/dev/ttyUSB*`; the small one is `/dev/ydlidar` |
| Hiwonder | control board / lidar | `/dev/ttyACM0` / `/dev/ttyUSB0` |
| TurtleBot3 | OpenCR board / lidar | `/dev/ttyACM0` / `/dev/ttyUSB0` |

Some Limo units use `/dev/ttyTHS1` for the base. If the base does not answer, start with `port_name:=ttyTHS1`.

## Problems

| Problem | Try |
|---|---|
| `exec format error` | You are on a PC. The images are for ARM64 robots |
| `no space left on device` | Free some space, or put Docker on a bigger disk |
| Lidar or base not found | `ls /dev/tty*` on the robot, and check that you used `--privileged -v /dev:/dev` |
| ROS topics not visible from another computer | The robots were set up to keep ROS traffic on the robot. Unset `CYCLONEDDS_URI`, and use the same `ROS_DOMAIN_ID` on both |
| Robot moves the wrong way on the map | Set its start position in RViz with **2D Pose Estimate** |

## Licence

This repository's own files are under the licence in [LICENSE](LICENSE). ROS 2, Nav2, TurtleBot3, the AgileX, Hiwonder, Orbbec and
YDLIDAR packages keep the licences of their authors.

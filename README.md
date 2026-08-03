Here is the complete, end-to-end `README.md` for your GitHub repository. It covers everything from fresh Docker and NVIDIA Container Toolkit installation on the Limo Pro (Jetson Orin Nano / Ubuntu 20.04 arm64) to pulling your public Docker Hub image, running the container, and launching ROS 2.

---

```markdown
# AgileX Limo Pro ROS 2 Humble Docker Environment

A complete, self-contained, plug-and-play **ROS 2 Humble** Docker setup pre-configured for the **AgileX Limo Pro** (Jetson Orin Nano / Ubuntu 20.04 / arm64 architecture). 

This environment comes pre-installed with all necessary ROS 2 Humble packages, dependencies, YDLidar drivers, and hardware interface fixes for serial motor control (`/dev/ttyTHS0`) and lidar sensors (`/dev/ttyUSB0`).

---

## 📋 System Requirements

- **Robot:** AgileX Limo / Limo Pro
- **Computer:** NVIDIA Jetson Orin Nano (aarch64 / arm64)
- **Host OS:** Ubuntu 20.04 / JetPack 5.x (L4T R35.x)
- **Container Registry:** [Docker Hub Image](https://hub.docker.com/r/rohithmeti2005/agilex_limo_pro_ros2_humble_workspace)

---

## 🛠️ Step 1: Install Docker & NVIDIA Container Toolkit (Host Setup)

If setting up a fresh Limo Pro, follow this exact sequence on the host OS to install Docker Engine and enable GPU passthrough via the NVIDIA Container Toolkit.

### 1. Pre-checks & Cleanup
Check if a prior Docker installation exists:
```bash
docker --version
which docker
apt list --installed 2>/dev/null | grep -i docker
lsb_release -a
uname -m          # Expect output: aarch64
df -h /

```

If an older or broken Docker installation exists, remove it cleanly:

```bash
sudo apt remove -y docker docker-engine docker.io containerd runc 2>/dev/null
sudo apt autoremove -y

```

### 2. Install Docker Engine

Install Docker using the official convenience script (safe for Ubuntu 20.04 on arm64):

```bash
sudo apt update
curl -fsSL [https://get.docker.com](https://get.docker.com) | sh

```

*(Note: A deprecation warning for Ubuntu 20.04 is expected and safe to proceed with).*

Configure non-root user access so you don't need `sudo` for Docker commands:

```bash
sudo usermod -aG docker $USER
newgrp docker

```

Verify Docker installation:

```bash
docker --version
docker run --rm hello-world

```

### 3. Install NVIDIA Container Toolkit (GPU Passthrough)

*Note: This sequence explicitly targets Ubuntu 20.04 / JetPack 5.x arm64 systems.*

Add the official NVIDIA container repository key and list:

```bash
distribution=$(. /etc/os-release; echo $ID$VERSION_ID)
curl -fsSL [https://nvidia.github.io/libnvidia-container/gpgkey](https://nvidia.github.io/libnvidia-container/gpgkey) | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L [https://nvidia.github.io/libnvidia-container/$distribution/libnvidia-container.list](https://nvidia.github.io/libnvidia-container/$distribution/libnvidia-container.list) | \
  sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
  sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list

sudo apt update
sudo apt install -y nvidia-container-toolkit

```

Configure Docker to use the NVIDIA runtime and restart the service:

```bash
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker

```

Test GPU runtime availability using an arm64/L4T image:

```bash
docker run --rm --runtime=nvidia --gpus all dustynv/l4t-base:r35.3.1

```

---

## 📥 Step 2: Download / Pull the Docker Image

You can obtain the master pre-configured image directly from Docker Hub or load it offline from an archived `.tar` file.

### Option A: Pull from Docker Hub (Recommended)

Run this command on your Limo terminal to pull the pre-built 3.5 GB compressed image:

```bash
docker pull rohithmeti2005/agilex_limo_pro_ros2_humble_workspace:latest

```

### Option B: Load Offline `.tar` Image (Alternative)

If you transferred the offline tarball (`limo_humble_docker.tar`) directly to your robot via `scp` or USB drive:

```bash
docker load -i limo_humble_docker.tar

```

Verify that the image is loaded into your local registry:

```bash
docker images

```

---

## 🚀 Step 3: Run and Manage the Container

### 1. Launch the Container (Initial Setup)

Run this command to create and enter the interactive container with full host network access and device mappings (`/dev`):

```bash
docker run -it \
  --privileged \
  -v /dev:/dev \
  --net=host \
  --name limo_humble \
  rohithmeti2005/agilex_limo_pro_ros2_humble_workspace:latest bash

```

### 2. Daily Workflow (Re-entering Container)

If the container has already been created and the Limo is powered on, wake up and attach to the container:

```bash
docker start limo_humble
docker exec -it limo_humble bash

```

---

## 🎮 Step 4: Launching ROS 2 Workspace & Control

Inside the container terminal shell (`root@master:/workspace#`):

### 1. Launch Limo Bringup

Source the pre-built workspace and launch the core bringup node (chassis base driver + YDLidar driver + TF publishers):

```bash
source install/setup.bash
ros2 launch limo_bringup limo_start.launch.py

```

### 2. Drive the Limo (Teleop Keyboard)

Open a **second terminal window** on the host, attach to the running container, and start keyboard control:

```bash
docker exec -it limo_humble bash
cd /workspace
source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard

```

---

## 🔧 Hardware Interface Configuration

The workspace is pre-configured with the following hardware device paths:

| Device | Interface Path | Launch File Location |
| --- | --- | --- |
| **Base MCU Serial** | `/dev/ttyTHS0` | `src/limo_base/launch/limo_base.launch.py` |
| **YDLidar Driver** | `/dev/ttyUSB0` | `src/ydlidar_ros2_driver/params/ydlidar.yaml` |

If communication fails, verify on the host system that serial and USB nodes are recognized:

```bash
ls -l /dev/ttyTHS* /dev/ttyUSB*

```

---

## 🔄 Optional: Enable Container Auto-Start on Boot

To automatically boot the container whenever the Limo powers on:

```bash
docker update --restart unless-stopped limo_humble

```

```

```

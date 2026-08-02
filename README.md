# AgileX Limo ROS 2 Humble Docker Workspace

A plug-and-play, self-contained Docker environment for running **ROS 2 Humble** on the AgileX Limo AMR. 

This repository contains the full ROS 2 Humble workspace pre-configured for AgileX Limo hardware, featuring fixes for UART MCU communication (`/dev/ttyTHS0`) and YDLidar drivers (`/dev/ttyUSB0`).

---

## Features

- **ROS 2 Humble Support:** Runs Humble seamlessly on legacy Jetson/Ubuntu host environments.
- **Pre-Configured Hardware Mapping:**
  - Base MCU UART serial port set to `/dev/ttyTHS0`.
  - YDLidar driver pre-bound to `/dev/ttyUSB0`.
- **Pre-Built Workspace (`/workspace`):**
  - `limo_base`, `limo_bringup`, `limo_description`, `limo_msgs`
  - Integrated `ydlidar_ros2_driver` & `ydlidar_sdk`
  - Pre-installed navigation and utility packages.

---

## 🛠️ Prerequisites

- AgileX Limo AMR (Jetson Nano / Xavier NX base)
- Docker installed on host OS
- Access to serial interfaces (`/dev/ttyTHS0`, `/dev/ttyUSB0`)

---

## 📥 Quick Start & Deployment

### Option A: Using the Pre-Built Docker Tarball
1. Download the pre-built Docker image tarball (`limo_humble_docker.tar`).
2. Load the image into Docker:
   ```bash
   docker load -i limo_humble_docker.tar

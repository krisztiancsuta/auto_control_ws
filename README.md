# Autonomous Car — ROS 2 Control Workspace

This repository contains the ROS 2 workspace with the packages responsible for controlling the autonomous car.
Development is split across subsystems; this repository covers the **low-level control** layer, which interfaces directly with the car's actuators (steering, throttle, braking).

---

## Table of Contents

- [Packages](#packages)
- [Requirements](#requirements)
- [Workspace Setup](#workspace-setup)
- [Build Guide](#build-guide)
- [Clean the Workspace](#clean-the-workspace)

---

## Packages

| Package | Type | Description |
|---|---|---|
| `low_level_control` | C++ (ament_cmake) | Handles low-level actuation commands for steering, throttle and braking. Interfaces with hardware drivers and exposes ROS 2 topics/services for higher-level planners. |

---

## Requirements

- **ROS 2 Humble Hawksbill** — [Installation Guide](https://docs.ros.org/en/humble/Installation.html)
- **colcon** build tool
- **CMake** >= 3.8
- **C++17** compatible compiler (GCC or Clang)

---

## Workspace Setup

```bash
# 1. Clone the repository
git clone <repository-url> auto_control_ws
cd auto_control_ws

# 2. Source ROS 2
source /opt/ros/humble/setup.bash

# 3. Install dependencies
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

---

## Build Guide

```bash
# From the workspace root
cd auto_control_ws

# Source ROS 2 if not already done
source /opt/ros/humble/setup.bash

# Build the workspace
colcon build --symlink-install

# Source the local install
source install/setup.bash
```

To build only a specific package:

```bash
colcon build --symlink-install
```

---

## Clean the Workspace

```bash
rm -rf build/ install/ log/
```
 
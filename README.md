# Autonomous Car — ROS 2 Control Workspace

This repository contains the ROS 2 workspace with the packages responsible for controlling the autonomous car.
Development is split across subsystems; this repository covers the **low-level control** layer, which bridges high-level motion commands to the car’s steering hardware and to the wheel controller running on a microcontroller (micro-ROS).

---

## Table of Contents

- [How to use it](#how-to-use-it)
- [How the system works](#how-the-system-works)
- [Message types](#message-types)
- [User Guide](#user-guide)
- [Packages](#packages)
- [Requirements](#requirements)
- [Workspace Setup](#workspace-setup)
- [Build Guide](#build-guide)
- [Clean the Workspace](#clean-the-workspace)

---

## How to use it

After you bring up the stack ([User Guide](#user-guide): build, source, Micro-ROS agent, and `car_control_node`), publish `**geometry_msgs/msg/Twist`** on `**/cmd_vel**`. The node maps that command to wheel reference speed and steering; once that topic is live, **the car is ready to go.**

Use `**linear.x`** for reference speed in **m/s** and `**angular.z`** for steering in **radians** (see [Message types](#message-types) for details). If `/cmd_vel` stops for about **one second**, reference speed is held at **0 m/s** and steering **centres once** so the vehicle does not continue on a stale command.

---

## How the system works

```mermaid
flowchart TB
  subgraph HOST["Host — ROS 2 computer (this workspace)"]
    direction TB
    PL[Top user]
    CC[car_control_node]
    DDS["DDS topic graph<br/>(/ref_speed, telemetry, …)"]
    AG[micro_ros_agent]
    SERVO[Steering servo]

    PL -->|"/cmd_vel (Twist)"| CC
    CC -->|"/ref_speed (Float64)"| DDS
    DDS <-->|"DDS ↔ agent"| AG
    DDS -->|subscribe / log| CC
    CC -->|I2C / ServoKit| SERVO
  end

  subgraph CLIENT["Client — microcontroller (micro-ROS)"]
    direction TB
    FW["Firmware node<br/>(e.g. state_space_controller)"]
    ESC[Motor / ESC]

    FW -->|PWM| ESC
  end

  AG <-->|"serial USB or UART<br/>(topics both ways)"| FW
```



Bring-up steps: [User Guide](#user-guide).

---

## Message types

### `/cmd_vel` — `geometry_msgs/msg/Twist` (subscription)


| Field                    | Used | Meaning                                                                                   |
| ------------------------ | ---- | ----------------------------------------------------------------------------------------- |
| `linear.x`               | Yes  | Reference wheel linear speed (**m/s**); forwarded to `/ref_speed`.                        |
| `angular.z`              | Yes  | Steering angle (**radians**), clamped to approximately **±π/2**; mapped to servo degrees. |
| All other `Twist` fields | No   | Ignored.                                                                                  |


### `/ref_speed` — `std_msgs/msg/Float64` (publication)

Single field `data`: reference speed in **m/s** for the micro-ROS client.

### Micro-ROS client topics — `std_msgs` only

The firmware side uses `**std_msgs`** messages on the same topic names the bridge expects:


| Topic             | Message   | Direction (relative to host)       | Role                                      |
| ----------------- | --------- | ---------------------------------- | ----------------------------------------- |
| `/ref_speed`      | `Float64` | Host publishes → device subscribes | Commanded reference speed (m/s).          |
| `/measured_speed` | `Float64` | Device publishes → host subscribes | Estimated wheel speed (m/s).              |
| `/encoder_count`  | `Int64`   | Device publishes → host subscribes | Raw quadrature encoder counts.            |
| `/control_force`  | `Float64` | Device publishes → host subscribes | Controller effort (N) before PWM mapping. |


For field-level detail and firmware notes, see **[CLIENT_Messages.md](CLIENT_Messages.md)**.

---

## User Guide

### Prerequisites

- ROS 2 **Humble** and workspace dependencies installed (`rosdep` as below).
- `**micro_ros_agent`** available on your machine (used by the example launch file).
- Python hardware stack on the machine running `car_control_node`: the node imports `**board`**, `**busio**`, and `**adafruit_servokit**` (Adafruit Blinka / ServoKit and I2C); install these for your board before running the node.

### Build and source

```bash
cd auto_control_ws
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### Run with Micro-ROS Agent and car control

Defaults: serial `/dev/ttyTHS1`, baud `460800`, agent verbosity `0` (quiet). `car_control_node` logs a micro-ROS ping every 5 s when MCU telemetry is active. Override if needed:

```bash
ros2 launch car_control car_control_with_microros.launch.py
# ros2 launch car_control car_control_with_microros.launch.py serial_port:=/dev/ttyUSB0 baud_rate:=921600
# ros2 launch car_control car_control_with_microros.launch.py agent_verbose:=6
```

The launch file starts `**micro_ros_agent**` (serial transport) and `**car_control_node**`.

### Run only the car control node

Use this when the agent is already running or transport is set up differently:

```bash
ros2 run car_control car_control_node
```

Use `ros2 run car_control car_control_node --help` for CLI options (for example `--quiet` to disable colored logging).

### Quick manual test of `/cmd_vel`

With the node running and agent connected, you can publish a test command:

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.5}, angular: {z: 0.785}}"
```

Interpretation: **0.5 m/s** reference speed and **0.785 rad** steering (~45° right, within the clamped range).

### Watchdog behaviour

If no new `/cmd_vel` message arrives for about **1 second**, the node repeatedly publishes `**/ref_speed` = 0** and centres the steering **once** when entering that idle state (it does not re-command the servo every watchdog tick).

---

## Packages


| Package       | Type                    | Description                                                                                                                                     |
| ------------- | ----------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------- |
| `car_control` | Python (`ament_python`) | Bridge: `/cmd_vel` → `/ref_speed` + I2C steering; subscribes to micro-ROS telemetry topics. Includes launch file to run with `micro_ros_agent`. |


---

## Requirements

- **ROS 2 Humble Hawksbill** — [Installation Guide](https://docs.ros.org/en/humble/Installation.html)
- **colcon** build tool
- **CMake** >= 3.8 (for mixed workspaces / dependencies)
- **Python 3** with `rclpy` and the `car_control` runtime dependencies (geometry_msgs, std_msgs, ServoKit/I2C libraries on the target board)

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
colcon build --symlink-install --packages-select car_control
```

---

## Clean the Workspace

```bash
rm -rf build/ install/ log/
```


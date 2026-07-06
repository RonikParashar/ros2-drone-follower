# Drone System Assessment

A ROS 2 autonomous drone tracking system built with **PX4 SITL**, **Gazebo Harmonic**, and **MAVSDK**. The system autonomously tracks a simulated ground vehicle while monitoring safety conditions, logging telemetry, and generating post-flight analysis.

---
![alt text](image.png)
# Features

* Autonomous drone tracking of a moving ground vehicle
* PX4 Offboard control using MAVSDK
* Gazebo Harmonic simulation
* Modular ROS 2 architecture
* Configurable parameters through `params.yaml`
* Fault detection and safety monitoring
* Flight telemetry logging
* Flight path visualization
* Log summary generation

---

# System Architecture

```text
                     Gazebo Harmonic
                           │
          ┌────────────────┴────────────────┐
          │                                 │
     Prius Hybrid                     PX4 SITL Drone
          │                                 │
          │                                 │
   NavSat Bridge                      MAVSDK Server
          │                                 │
          └──────────────┬──────────────────┘
                         │
                car_position_bridge
                         │
                         ▼
                 /car/position Topic
                         │
                         ▼
                     follower
                         │
                /drone/waypoint
                         │
                         ▼
                 drone_controller
                         │
                  MAVSDK Offboard
```

---

# Repository Structure

```text
drone_system/

├── assets/
│   ├── models/
│   │   └── prius_hybrid/
│   └── worlds/
│       └── default.sdf
│
├── config/
│   └── params.yaml
│
├── launch/
│   └── full_stack.launch.py
│
├── tools/
│   ├── log_summary.py
│   └── plot_run.py
│
├── outputs/
│   ├── logs/
│   ├── plots/
│   └── summaries/
│
├── drone_system/
│   ├── car_mover.py
│   ├── car_position_bridge.py
│   ├── follower.py
│   ├── drone_controller.py
│   └── logger.py
│
├── package.xml
├── setup.py
├── README.md
└── ANALYSIS.md
```

---

# Prerequisites

* Ubuntu 24.04 LTS
* ROS 2 Jazzy
* PX4 Autopilot
* Gazebo Harmonic
* MAVSDK
* Micro XRCE Agent
* ros_gz_bridge

---

# Additional Gazebo Assets (Required)

This project uses a custom Gazebo world and the **Prius Hybrid** vehicle model, which are not included in a default PX4 SITL installation.

Before running the project:

## 1. Replace the default Gazebo world

Copy the provided world file:

```text
assets/worlds/default.sdf
```

and replace the default Gazebo world used by your PX4 installation.

---

## 2. Install the Prius Hybrid model

The required vehicle model is provided in:

```text
assets/models/prius_hybrid/
```

Copy the entire folder to any location accessible by Gazebo.

Example:

```text
~/gazebo_models/prius_hybrid/
```

---

## 3. Update the model path

Open the copied `default.sdf`.

Locate the vehicle include:

```xml
<include>
    <uri>file:///absolute/path/to/prius_hybrid</uri>
</include>
```

Replace the path with the absolute path where you copied the Prius model.

Example:

```xml
<include>
    <uri>file:///home/username/gazebo_models/prius_hybrid</uri>
</include>
```

---

## 4. Verify the simulation

Launch PX4 SITL once and verify:

* The Prius Hybrid model appears correctly.
* No missing model errors are reported.
* Gazebo starts successfully.

---

# Build

Clone the repository into your ROS 2 workspace.

```bash
cd ~/ros_ws/src
git clone <repository_url>
```

Build the workspace.

```bash
cd ~/ros_ws

colcon build --symlink-install

source install/setup.bash
```

---

# Running the System

Launch the complete simulation stack.

```bash
ros2 launch drone_system full_stack.launch.py
```

The launch file starts:

* Micro XRCE Agent
* PX4 SITL
* Gazebo Harmonic
* ROS-Gazebo Bridges
* Car Mover
* Car Position Bridge
* Follower Node
* Drone Controller

---

# Log Summary

Generate the log summary after the simulation.

```bash
python3 ~/ros_ws/src/drone_system/tools/log_summary.py
```

The summary includes:

* Total warnings
* Total errors
* Unique error types
* First error
* Last error

---

# Flight Visualization

Generate flight plots.

```bash
python3 ~/ros_ws/src/drone_system/tools/plot_run.py
```

The generated plots include:

* Drone trajectory
* Vehicle trajectory
* Drone altitude
* Gazebo Real-Time Factor (RTF)
* Message frequency

---

# Configuration

All configurable parameters are located in:

```text
config/params.yaml
```

Examples include:

* Follow offset
* Flight altitude
* Car timeout
* Position jump threshold
* Geofence radius
* RTF threshold
* Logging location
* Retry limits

No safety-critical values are hardcoded.

---

# Failure Handling

The system detects and handles:

* Car position timeout
* PX4 arming failure with automatic retry
* Large GPS position jumps
* Low Gazebo Real-Time Factor (RTF)
* Waypoint timeout
* Geofence violations

All events are logged automatically.

---

# Generated Outputs

Simulation outputs are saved inside the package.

```text
outputs/

├── logs/
│   └── flight_log.jsonl
│
├── plots/
│   └── flight_plot.png
│
└── summaries/
│   └── summary.txt
```

---

# Future Improvements

Possible future enhancements include:

* Vision-based vehicle tracking
* Dynamic obstacle avoidance
* Multi-drone coordination
* Autonomous mission planning
* Deployment on real PX4 hardware

---

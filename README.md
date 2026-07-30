# ROS Catkin Workspace

ROS packages used to connect PX4, Gazebo, MAVLink/MAVROS, custom control
interfaces, wind-disturbance commands, and MATLAB/Simulink-compatible data.

This repository is included as a submodule of
[`px4-ros-simulation-testbed`](https://github.com/Gipyo-Park/px4-ros-simulation-testbed).

## Package Map

| Package | Role | Classification |
| --- | --- | --- |
| `airo_control_interface/` | Outer-loop control interface, finite-state-machine operation, and trajectory commands for Gazebo or motion-capture flight | Integrated upstream component |
| `gazebo_ros_pkgs/` | ROS messages, services, and plugins for Gazebo Classic integration | Integrated upstream component |
| `mavlink/` | MAVLink protocol definitions and generated communication headers | Integrated upstream component |
| `mavros/` | MAVLink–ROS bridge and project-specific fault-command forwarding | Integrated and modified |
| `my_wind_pkg/` | ROS nodes that publish gust and stochastic wind conditions | Custom package |
| `px4_bridge_msgs/` | Custom torque/thrust messages and PX4-to-ROS/Simulink bridge | Custom package |

## Custom Packages

### `my_wind_pkg`

Publishes wind conditions used by the Gazebo wind plugin.

| Executable | Purpose |
| --- | --- |
| `ros_wind_gust_pub` | Publishes gust-type wind commands |
| `ros_wind_normal_distribution_pub` | Publishes stochastic wind conditions based on a normal distribution |

Source:

```text
my_wind_pkg/
├── CMakeLists.txt
├── package.xml
└── src/
    ├── ros_wind_gust_pub.cpp
    └── ros_wind_normal_distribution_pub.cpp
```

### `px4_bridge_msgs`

Defines ROS messages and converts PX4/MAVLink setpoints into ROS message forms
that can be consumed by MATLAB/Simulink.

| Component | Purpose |
| --- | --- |
| `TorqueSetpoint.msg` | Vehicle torque-setpoint message |
| `ThrustSetpoint.msg` | Vehicle thrust-setpoint message |
| `scripts/mavlink_to_ros.py` | Receives PX4 MAVLink setpoints and publishes ROS and `geometry_msgs/Vector3` topics |

Published data includes:

- `/torque_setpoint`
- `/torque_vector`
- `/thrust_setpoint`
- `/thrust_vector`

## Modified Integration

### MAVROS fault-command interface

`mavros/mavros_extras/src/plugins/keyboard_command.cpp` subscribes to ROS fault
commands and forwards the selected failure mode and motor number through
MAVLink.

| ROS input | Purpose |
| --- | --- |
| `failure_mode` | Selects the fault-command type |
| `failure_number` | Selects the affected motor or fault index |

## Control and Trajectory Packages

`airo_control_interface` contains:

- PX4-based outer-loop controller integration
- Finite-state-machine flight operation
- Automatic takeoff, hover, landing, and trajectory following
- MPC, backstepping, and sliding-mode controller implementations
- Gazebo and Vicon launch configurations
- Circle, point, and lemniscate trajectory generators

This package is an integrated upstream component. Its original documentation and
license should remain preserved.

## Communication Flow

```mermaid
flowchart LR
    A["Scenario / Control Node"] --> B["ROS Topics"]
    B --> C["MAVROS / MAVLink"]
    C --> D["PX4"]
    D --> E["Torque & Thrust Setpoints"]
    E --> F["ROS / Simulink Evaluation"]
```

## Related Documentation

- [Main testbed repository](https://github.com/Gipyo-Park/px4-ros-simulation-testbed)
- [PX4 Autopilot](https://github.com/PX4/PX4-Autopilot)
- [MAVROS](https://github.com/mavlink/mavros)
- [MAVLink](https://github.com/mavlink/mavlink)
- [Gazebo ROS packages](https://github.com/ros-simulation/gazebo_ros_pkgs)

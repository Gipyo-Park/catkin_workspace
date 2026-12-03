# ROS Catkin Workspace

ROS 1 (Noetic) packages of the PX4 octocopter SILS testbed: the MAVROS plugin
that carries motor-failure commands to PX4, the MPC position controller, the
PX4 thrust/torque bridge for MATLAB/Simulink, and the wind test publishers.

This repository is included as a submodule of
[`px4-ros-simulation-testbed`](https://github.com/Gipyo-Park/px4-ros-simulation-testbed).
See [`docs/sils.md`](https://github.com/Gipyo-Park/px4-ros-simulation-testbed/blob/main/docs/sils.md)
there for the full data flow.

## Package Map

| Package | Role | Status |
| --- | --- | --- |
| `mavros/` | MAVLink–ROS bridge (MAVROS 1.18.0) with the `keyboard_command` failure-command plugin | Modified upstream |
| `airo_control_interface/` | FSM-based outer-loop control interface; the **position MPC** used in the thesis, plus additional MPC variants | Modified upstream |
| `px4_bridge_msgs/` | Thrust/torque setpoint messages and the MAVLink → ROS bridge script | Custom |
| `my_wind_pkg/` | Simple wind-topic publishers for testing the Gazebo wind plugin | Custom (test only) |
| `gazebo_ros_pkgs/` | Gazebo Classic ROS integration (noetic-devel) | Upstream |
| `mavlink/` | MAVLink definitions and generated headers used by MAVROS | Upstream |

## Modified Integration

### MAVROS failure-command plugin

`mavros/mavros_extras/src/plugins/keyboard_command.cpp` (registered in
`mavros_plugins.xml`; message `mavros/mavros_msgs/msg/key_command.msg`) subscribes to:

| Topic | Type | Meaning |
| --- | --- | --- |
| `/mavros/keyboard_command/failure_mode` | `std_msgs/Char` | Allocation mode, e.g. 101 (`e`) or 102 (`f`) |
| `/mavros/keyboard_command/failure_number` | `std_msgs/Float32` | Failed motor 1–8; 0 clears the failure |

and forwards them to PX4 as a MAVLink `NAMED_VALUE_FLOAT` (name = mode character,
value = motor number). PX4 turns this into the uORB topics that the modified
control allocator reads. The meaning of each mode, including FTC on/off, is
described in the testbed's
[`docs/sils.md`](https://github.com/Gipyo-Park/px4-ros-simulation-testbed/blob/main/docs/sils.md#motor-fault-injection).

Example (motor 1 failed, mode 101):

```bash
rostopic pub -1 /mavros/keyboard_command/failure_mode std_msgs/Char "data: 101"
rostopic pub -1 /mavros/keyboard_command/failure_number std_msgs/Float32 "data: 1.0"
```

`mavros_extras/CMakeLists.txt` includes the generated MAVLink headers from
`${CMAKE_SOURCE_DIR}/src/mavlink/generated/include`, so the workspace must keep
`mavlink/` at `src/mavlink`.

### MPC position controller (`airo_control_interface`)

Based on [HKPolyU-UAV/airo_control_interface](https://github.com/HKPolyU-UAV/airo_control_interface)
and adapted to the Octo-H.

| File | Content |
| --- | --- |
| `airo_control/config/gazebo/fsm_gazebo.yaml` | `controller_type` (`mpc`, `backstepping`, `slidingmode`, `unified_mpc`, `cascaded_mpc_v2`) and `use_attitude_controller` |
| `airo_control/config/gazebo/mpc_gazebo.yaml` | MPC weights, hover thrust (0.505 for the Octo-H), attitude time constants, ±30° roll/pitch limits |
| `airo_control/src/controller/mpc.cpp` | Position MPC (acados): states position, velocity, roll, pitch; inputs thrust, roll and pitch commands |
| `airo_control/src/controller/attitude_mpc.cpp`, `unified_mpc*.cpp`, `position_xy_mpc.cpp`, `attitude_altitude_mpc.cpp` | Additional MPC variants added in this project (not used for the thesis results) |
| `airo_control/acados_scripts/*.py` | acados OCP generators for the MPC variants |
| `airo_control/launch/gazebo/fsm_gazebo.launch` | Launches the controller FSM for Gazebo |

The thesis "MPC" configuration is `controller_type: mpc` with
`use_attitude_controller: false`: the MPC sends collective thrust and roll/pitch
setpoints (`mavros_msgs/AttitudeTarget`) to PX4, and PX4's own attitude
controller and the modified control allocator do the rest. The "PID"
configuration does not run this package; it uses PX4's internal position
controller.

The original package documentation is kept in
[`airo_control_interface/README.md`](./airo_control_interface/README.md).

## Custom Packages

### `px4_bridge_msgs`

| Component | Purpose |
| --- | --- |
| `msg/ThrustSetpoint.msg`, `msg/TorqueSetpoint.msg` | Vehicle thrust/torque setpoint messages |
| `scripts/mavlink_to_ros.py` | Reads the custom PX4 MAVLink streams from `udpin:127.0.0.1:14552` and publishes `/thrust_setpoint`, `/thrust_vector`, `/torque_setpoint`, `/torque_vector` |

The UDP port is fed by MAVProxy, which splits the PX4 stream (14550) into
14551 for QGroundControl and 14552 for this bridge. The `*_vector` topics
(`geometry_msgs/Vector3`) are read by the Simulink evaluation model.

### `my_wind_pkg`

| Executable | Purpose |
| --- | --- |
| `ros_wind_gust_pub` | Publishes `/wind_gust_pub` |
| `ros_wind_normal_distribution_pub` | Publishes the normal-distribution wind topics |

Both nodes publish fixed zero values at 100 Hz and are only for checking the
Gazebo wind plugin. In the SILS campaign the wind topics are published by the
Simulink model, so do not run these nodes at the same time.

## Communication Flow

```mermaid
flowchart LR
    SL["MATLAB/Simulink"] -- "failure topics" --> KC["MAVROS keyboard_command"]
    MPC["airo_control_interface<br/>(MPC)"] -- "AttitudeTarget" --> MV["MAVROS"]
    KC -- "NAMED_VALUE_FLOAT" --> PX4["PX4"]
    MV -- "MAVLink" --> PX4
    PX4 -- "MAVLink 14550" --> MP["MAVProxy"]
    MP -- "14551" --> QGC["QGroundControl"]
    MP -- "14552" --> BR["px4_bridge_msgs<br/>mavlink_to_ros.py"]
    BR -- "/thrust_vector, /torque_vector" --> SL
    PX4 -- "state via MAVROS" --> SL
    SL -- "wind topics" --> GZ["Gazebo wind plugin"]
```

## Related Documentation

- [Main testbed repository](https://github.com/Gipyo-Park/px4-ros-simulation-testbed)
- [PX4 Autopilot](https://github.com/PX4/PX4-Autopilot)
- [MAVROS](https://github.com/mavlink/mavros)
- [MAVLink](https://github.com/mavlink/mavlink)
- [Gazebo ROS packages](https://github.com/ros-simulation/gazebo_ros_pkgs)
- [AIRo Control Interface](https://github.com/HKPolyU-UAV/airo_control_interface)

# ROS Catkin Workspace

PX4 옥토콥터 SILS 테스트베드의 ROS 1 (Noetic) package 모음입니다. 고장 명령을
PX4로 전달하는 MAVROS plugin, MPC position controller, MATLAB/Simulink용 PX4
thrust/torque bridge, wind 테스트용 publisher가 들어 있습니다.

이 저장소는
[`px4-ros-simulation-testbed`](https://github.com/Gipyo-Park/px4-ros-simulation-testbed)
의 submodule입니다. 전체 data flow는 그 저장소의
[`docs/sils.md`](https://github.com/Gipyo-Park/px4-ros-simulation-testbed/blob/main/docs/sils.md)
를 참고하세요.

## Package 구성 (Package Map)

| Package | 역할 | 상태 |
| --- | --- | --- |
| `mavros/` | MAVLink–ROS bridge (MAVROS 1.18.0) + 고장 명령용 `keyboard_command` plugin | Upstream 수정 |
| `airo_control_interface/` | FSM 기반 outer-loop control interface. 논문에서 사용한 **position MPC** 와 추가 MPC 변형 포함 | Upstream 수정 |
| `px4_bridge_msgs/` | Thrust/torque setpoint message와 MAVLink → ROS bridge 스크립트 | 자체 개발 |
| `my_wind_pkg/` | Gazebo wind plugin 확인용 간단한 wind topic publisher | 자체 개발 (테스트 전용) |
| `gazebo_ros_pkgs/` | Gazebo Classic ROS integration (noetic-devel) | Upstream |
| `mavlink/` | MAVROS가 사용하는 MAVLink 정의와 생성된 header | Upstream |

## 수정한 부분 (Modified Integration)

### MAVROS 고장 명령 plugin

`mavros/mavros_extras/src/plugins/keyboard_command.cpp`
(`mavros_plugins.xml` 에 등록, message는 `mavros/mavros_msgs/msg/key_command.msg`)가
아래 topic을 subscribe합니다.

| Topic | Type | 의미 |
| --- | --- | --- |
| `/mavros/keyboard_command/failure_mode` | `std_msgs/Char` | Allocation mode, 예: 101 (`e`), 102 (`f`) |
| `/mavros/keyboard_command/failure_number` | `std_msgs/Float32` | 고장 모터 번호 1–8, 0이면 고장 해제 |

받은 값은 MAVLink `NAMED_VALUE_FLOAT` (name = mode 문자, value = 모터 번호)로 PX4에
전달됩니다. PX4는 이를 uORB topic으로 바꾸고, 수정된 control allocator가 읽습니다.
FTC on/off를 포함한 각 mode의 의미는 테스트베드의
[`docs/sils.md`](https://github.com/Gipyo-Park/px4-ros-simulation-testbed/blob/main/docs/sils.md#motor-fault-injection)
에 정리되어 있습니다.

예시 (mode 101, 1번 모터 고장):

```bash
rostopic pub -1 /mavros/keyboard_command/failure_mode std_msgs/Char "data: 101"
rostopic pub -1 /mavros/keyboard_command/failure_number std_msgs/Float32 "data: 1.0"
```

`mavros_extras/CMakeLists.txt` 는 생성된 MAVLink header를
`${CMAKE_SOURCE_DIR}/src/mavlink/generated/include` 에서 가져오므로, workspace에서
`mavlink/` 가 `src/mavlink` 위치에 있어야 합니다.

### MPC position controller (`airo_control_interface`)

[HKPolyU-UAV/airo_control_interface](https://github.com/HKPolyU-UAV/airo_control_interface)
를 바탕으로 Octo-H에 맞게 수정했습니다.

| 파일 | 내용 |
| --- | --- |
| `airo_control/config/gazebo/fsm_gazebo.yaml` | `controller_type` (`mpc`, `backstepping`, `slidingmode`, `unified_mpc`, `cascaded_mpc_v2`)과 `use_attitude_controller` |
| `airo_control/config/gazebo/mpc_gazebo.yaml` | MPC weight, hover thrust (Octo-H 0.505), attitude time constant, roll/pitch 제한 ±30° |
| `airo_control/src/controller/mpc.cpp` | Position MPC (acados). State: position, velocity, roll, pitch / Input: thrust, roll·pitch command |
| `airo_control/src/controller/attitude_mpc.cpp`, `unified_mpc*.cpp`, `position_xy_mpc.cpp`, `attitude_altitude_mpc.cpp` | 이 프로젝트에서 추가한 MPC 변형 (논문 결과에는 사용하지 않음) |
| `airo_control/acados_scripts/*.py` | MPC 변형별 acados OCP generator |
| `airo_control/launch/gazebo/fsm_gazebo.launch` | Gazebo용 controller FSM 실행 |

논문의 "MPC" 설정은 `controller_type: mpc`, `use_attitude_controller: false` 입니다.
MPC가 collective thrust와 roll/pitch setpoint (`mavros_msgs/AttitudeTarget`)를 PX4로
보내고, 나머지는 PX4의 attitude controller와 수정된 control allocator가 처리합니다.
"PID" 설정은 이 package를 실행하지 않고 PX4 내부 position controller를 사용합니다.

원래 package 문서는
[`airo_control_interface/README.md`](./airo_control_interface/README.md) 에 그대로 있습니다.

## 자체 개발 Package (Custom Packages)

### `px4_bridge_msgs`

| 구성 요소 | 용도 |
| --- | --- |
| `msg/ThrustSetpoint.msg`, `msg/TorqueSetpoint.msg` | 기체 thrust/torque setpoint message |
| `scripts/mavlink_to_ros.py` | `udpin:127.0.0.1:14552` 에서 PX4 custom MAVLink stream을 읽어 `/thrust_setpoint`, `/thrust_vector`, `/torque_setpoint`, `/torque_vector` 로 publish |

UDP port는 MAVProxy가 채워 줍니다. MAVProxy는 PX4 stream(14550)을
QGroundControl용 14551과 이 bridge용 14552로 나눕니다. `*_vector` topic
(`geometry_msgs/Vector3`)은 Simulink 평가 model이 읽습니다.

### `my_wind_pkg`

| Executable | 용도 |
| --- | --- |
| `ros_wind_gust_pub` | `/wind_gust_pub` publish |
| `ros_wind_normal_distribution_pub` | Normal-distribution wind topic publish |

두 node 모두 100 Hz로 고정된 0 값만 publish하며, Gazebo wind plugin 확인용입니다.
SILS campaign에서는 Simulink model이 wind topic을 publish하므로, 이 node들을 동시에
실행하지 마세요.

## 통신 흐름 (Communication Flow)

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

## 관련 문서 (Related Documentation)

- [메인 테스트베드 저장소](https://github.com/Gipyo-Park/px4-ros-simulation-testbed)
- [PX4 Autopilot](https://github.com/PX4/PX4-Autopilot)
- [MAVROS](https://github.com/mavlink/mavros)
- [MAVLink](https://github.com/mavlink/mavlink)
- [Gazebo ROS packages](https://github.com/ros-simulation/gazebo_ros_pkgs)
- [AIRo Control Interface](https://github.com/HKPolyU-UAV/airo_control_interface)

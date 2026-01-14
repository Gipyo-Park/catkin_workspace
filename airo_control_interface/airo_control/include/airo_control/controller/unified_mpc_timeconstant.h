#ifndef UNIFIED_MPC_H_
#define UNIFIED_MPC_H_

#include <iostream>

// Acados 관련 헤더
#include "acados/utils/print.h"
#include "acados_c/ocp_nlp_interface.h"
#include "acados_c/external_function_interface.h"
#include "acados/ocp_nlp/ocp_nlp_constraints_bgh.h"
#include "acados/ocp_nlp/ocp_nlp_cost_ls.h"

#include "blasfeo/include/blasfeo_d_aux.h"
#include "blasfeo/include/blasfeo_d_aux_ext_dep.h"

// Acados가 생성한 Unified OCP 모델 및 솔버 헤더
#include "unified_ocp_model/unified_ocp_model.h"
#include "acados_solver_unified_ocp.h"

// ROS 기본 헤더 및 메시지 타입
#include <ros/ros.h>
#include <mavros_msgs/AttitudeTarget.h>
#include <mavros_msgs/ActuatorControl.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/AccelStamped.h>
#include <sensor_msgs/BatteryState.h>
#include <airo_message/ReferenceStamped.h>
#include <airo_message/ReferencePreview.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float64MultiArray.h>

// TF2 및 Eigen (쿼터니언 <-> 오일러 변환)
#include <tf/tf.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <eigen3/Eigen/Dense>

/**
 * @class UNIFIED_MPC
 * @brief 위치 제어와 자세 제어를 통합한 단일 MPC 제어기 (1차 지연 액추에이터 동역학 포함)
 *
 * 이 클래스는 드론의 위치(x,y,z), 속도(vx,vy,vz), 자세(φ,θ,ψ), 각속도(p,q,r),
 * 그리고 액추에이터 상태(T_act, τx_act, τy_act, τz_act)를 하나의 최적 제어 문제로 풀어
 * 추력(Thrust)과 토크(τx,τy,τz) 명령을 동시에 계산합니다.
 *
 * 상태 벡터 (16차원): [x, y, z, vx, vy, vz, φ, θ, ψ, p, q, r, T_act, τx_act, τy_act, τz_act]
 * 제어 입력 (4차원): [T_cmd, τx_cmd, τy_cmd, τz_cmd]
 */
class UNIFIED_MPC
{
private:
    /**
     * @struct Param
     * @brief YAML 파일에서 로드되는 파라미터 구조체
     */
    struct Param
    {
        bool pub_debug;           // 디버그 메시지 발행 여부
        bool enable_preview;      // 궤적 시퀀스 추적 모드 활성화
        bool enable_thrust_model; // 비선형 추력 모델 사용 여부
        double mass;
        double hover_thrust;                                        // 호버링 추력 값 (정규화 0~1)
        double max_thrust;                                          // 최대 추력 [N]
        double max_torque_x, max_torque_y, max_torque_z;            // 최대 토크 [Nm]
        double max_phi, max_theta;                                  // 최대 Roll/Pitch 각도 [rad]
        std::vector<double> diag_cost_x, diag_cost_u, diag_cost_xn; // 비용 함수 가중치
    };

    /**
     * @enum SystemStates
     * @brief 상태 벡터 인덱스 정의 (16차원 - 1차 지연 모델)
     */
    enum SystemStates
    {
        x = 0,     // North 위치 [m]
        y = 1,     // East 위치 [m]
        z = 2,     // Up 위치 (고도) [m]
        vx = 3,    // North 속도 [m/s]
        vy = 4,    // East 속도 [m/s]
        vz = 5,    // Up 속도 [m/s]
        phi = 6,   // Roll 각 [rad]
        theta = 7, // Pitch 각 [rad]
        psi = 8,   // Yaw 각 [rad]
        p = 9,     // Roll rate [rad/s]
        q = 10,    // Pitch rate [rad/s]
        r = 11,    // Yaw rate [rad/s]
        // [NEW] 액추에이터 상태 (1차 지연 시스템의 출력)
        T_act = 12,     // 실제 추력 [N]
        tau_x_act = 13, // 실제 Roll 토크 [Nm]
        tau_y_act = 14, // 실제 Pitch 토크 [Nm]
        tau_z_act = 15  // 실제 Yaw 토크 [Nm]
    };

    /**
     * @enum ControlInputs
     * @brief 제어 입력 벡터 인덱스 정의 (4차원 - 명령값)
     */
    enum ControlInputs
    {
        thrust_cmd = 0,   // 추력 명령 [N]
        torque_x_cmd = 1, // Roll 토크 명령 [Nm]
        torque_y_cmd = 2, // Pitch 토크 명령 [Nm]
        torque_z_cmd = 3  // Yaw 토크 명령 [Nm]
    };

    /**
     * @struct SolverInput
     * @brief Acados 솔버 입력 데이터 구조체
     */
    struct SolverInput
    {
        double x0[UNIFIED_OCP_NX];                      // 초기 상태 (16차원)
        double yref[UNIFIED_OCP_N + 1][UNIFIED_OCP_NY]; // 중간 스텝 목표 (N+1 × 20차원)
        double yref_e[UNIFIED_OCP_NYN];                 // 종단 스텝 목표 (16차원)
    };

    /**
     * @struct SolverOutput
     * @brief Acados 솔버 출력 데이터 구조체
     */
    struct SolverOutput
    {
        double u0[UNIFIED_OCP_NU]; // 최적 제어 입력 (4차원: [T_cmd, τx_cmd, τy_cmd, τz_cmd])
        double x1[UNIFIED_OCP_NX]; // 다음 스텝 예측 상태 (16차원)
        double status;             // 솔버 상태 (0=성공)
        double kkt_res;            // KKT 잔차 (수렴 정도)
        double cpu_time;           // 계산 시간 [초]
    };

    /**
     * @struct ThrustModel
     * @brief 비선형 추력 모델 파라미터 (배터리 전압 보상용)
     */
    struct ThrustModel
    {
        float mass; // 드론 질량 [kg]
        float K1;   // 추력 계수 1
        float K2;   // 추력 계수 2 (전압 의존성)
        float K3;   // 추력 계수 3
    };

    // ROS Publisher
    ros::Publisher debug_pub; // 디버그 메시지 발행자

    // Acados 변수
    unified_ocp_solver_capsule *unified_mpc_capsule = unified_ocp_acados_create_capsule();
    SolverInput acados_in;
    SolverOutput acados_out;
    double acados_param[UNIFIED_OCP_N + 1][UNIFIED_OCP_NP];
    int acados_status;

    // 추력 모델
    ThrustModel thrust_model;

    // 내부 상태 변수
    Eigen::Vector3d ref_euler;     // 목표 오일러 각
    Eigen::Vector3d current_euler; // 현재 오일러 각
    Eigen::Vector3d target_euler;  // 계산된 목표 오일러 각

    // [NEW] 이전 제어 명령 저장 (액추에이터 상태 초기화용)
    double prev_thrust_cmd;
    double prev_torque_x_cmd;
    double prev_torque_y_cmd;
    double prev_torque_z_cmd;
    bool first_solve; // 첫 번째 solve 호출 여부

    // 중력 상수
    double g = 9.80665; // [m/s²]

public:
    Param param; // 외부에서 접근 가능한 파라미터

    UNIFIED_MPC(ros::NodeHandle &nh);
    ~UNIFIED_MPC();

    void pub_debug();
    void print_debug();
    double get_hover_thrust();

    bool set_intermediate_weights(const std::vector<double> &diag_weight_x,
                                  const std::vector<double> &diag_weight_u);
    bool set_terminal_weights(const std::vector<double> &diag_weight_xn);

    mavros_msgs::ActuatorControl solve(
        const geometry_msgs::PoseStamped &pose,
        const geometry_msgs::TwistStamped &twist,
        const geometry_msgs::AccelStamped &accel,
        const airo_message::ReferenceStamped &ref,
        const sensor_msgs::BatteryState &battery_state);

    mavros_msgs::ActuatorControl solve(
        const geometry_msgs::PoseStamped &pose,
        const geometry_msgs::TwistStamped &twist,
        const geometry_msgs::AccelStamped &accel,
        const airo_message::ReferencePreview &ref_preview,
        const sensor_msgs::BatteryState &battery_state);

    Eigen::Vector3d q2rpy(const geometry_msgs::Quaternion &quaternion);
    geometry_msgs::Quaternion rpy2q(const Eigen::Vector3d &euler);
    float inverse_thrust_model(const double &a_z, const float &voltage);
};

#endif // UNIFIED_MPC_H_
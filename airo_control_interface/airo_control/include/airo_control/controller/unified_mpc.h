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
 * @brief 위치 제어와 자세 제어를 통합한 단일 MPC 제어기
 *
 * 이 클래스는 드론의 위치(x,y,z), 속도(vx,vy,vz), 자세(φ,θ,ψ), 각속도(p,q,r)를
 * 하나의 최적 제어 문제로 풀어 추력(Thrust)과 토크(τx,τy,τz)를 동시에 계산합니다.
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
        bool pub_debug;                                             // 디버그 메시지 발행 여부
        bool enable_preview;                                        // 궤적 시퀀스 추적 모드 활성화
        bool enable_thrust_model;                                   // 비선형 추력 모델 사용 여부
        double mass;
        double hover_thrust;                                        // 호버링 추력 값 (정규화 0~1)
        double max_thrust;                                          // 최대 추력 [N]
        double max_torque_x, max_torque_y, max_torque_z;            // 최대 토크 [Nm]
        double max_phi, max_theta;                                  // 최대 Roll/Pitch 각도 [rad]
        std::vector<double> diag_cost_x, diag_cost_u, diag_cost_xn; // 비용 함수 가중치
    };

    /**
     * @enum SystemStates
     * @brief 상태 벡터 인덱스 정의 (12차원)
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
        r = 11     // Yaw rate [rad/s]
    };

    /**
     * @enum ControlInputs
     * @brief 제어 입력 벡터 인덱스 정의 (4차원)
     */
    enum ControlInputs
    {
        thrust = 0,   // 총 추력 [N]
        torque_x = 1, // Roll 토크 [Nm]
        torque_y = 2, // Pitch 토크 [Nm]
        torque_z = 3  // Yaw 토크 [Nm]
    };

    /**
     * @struct SolverInput
     * @brief Acados 솔버 입력 데이터 구조체
     */
    struct SolverInput
    {
        double x0[UNIFIED_OCP_NX];                      // 초기 상태 (12차원)
        double yref[UNIFIED_OCP_N + 1][UNIFIED_OCP_NY]; // 중간 스텝 목표 (N+1 × 16차원)
        double yref_e[UNIFIED_OCP_NYN];                 // 종단 스텝 목표 (12차원)
    };

    /**
     * @struct SolverOutput
     * @brief Acados 솔버 출력 데이터 구조체
     */
    struct SolverOutput
    {
        double u0[UNIFIED_OCP_NU]; // 최적 제어 입력 (4차원: [T, τx, τy, τz])
        double x1[UNIFIED_OCP_NX]; // 다음 스텝 예측 상태 (12차원)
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

    // 중력 상수
    double g = 9.80665; // [m/s²]

public:
    Param param; // 외부에서 접근 가능한 파라미터

    /**
     * @brief 생성자: YAML 파라미터 로드 및 Acados 솔버 초기화
     * @param nh ROS NodeHandle
     */
    UNIFIED_MPC(ros::NodeHandle &nh);

    /**
     * @brief 소멸자: 할당된 Acados 캡슐 메모리 해제
     */
    ~UNIFIED_MPC();

    /**
     * @brief 디버그 메시지 발행 (ROS 토픽)
     * 토픽: /airo_control/unified_mpc/debug
     * 데이터: [status, kkt_res, cpu_time]
     */
    void pub_debug();

    /**
     * @brief 콘솔 디버그 출력 (목표값 vs 현재값 비교)
     */
    void print_debug();

    /**
     * @brief 호버링 추력 값 반환
     * @return 호버링 추력 (0~1 정규화 값)
     */
    double get_hover_thrust();

    /**
     * @brief 중간 스텝 비용 함수 가중치 설정
     * @param diag_weight_x 상태 가중치 (12차원)
     * @param diag_weight_u 제어 입력 가중치 (4차원)
     * @return 성공 여부
     */
    bool set_intermediate_weights(const std::vector<double> &diag_weight_x,
                                  const std::vector<double> &diag_weight_u);

    /**
     * @brief 종단 스텝 비용 함수 가중치 설정
     * @param diag_weight_xn 종단 상태 가중치 (12차원)
     * @return 성공 여부
     */
    bool set_terminal_weights(const std::vector<double> &diag_weight_xn);

    /**
     * @brief [핵심] 통합 MPC 메인 솔버 함수 (단일 목표 지점)
     * @param pose 현재 드론 위치 및 자세 (NEU 쿼터니언)
     * @param twist 현재 선속도 및 각속도 (body frame)
     * @param accel 현재 선가속도 (사용 안 함, 인터페이스 호환용)
     * @param ref 단일 목표 지점 (위치, 속도, 자세)
     * @param battery_state 배터리 전압 (추력 보상용)
     * @return mavros_msgs::ActuatorControl 최적 제어 [τx, τy, τz, thrust]
     */
    mavros_msgs::ActuatorControl solve(
        const geometry_msgs::PoseStamped &pose,
        const geometry_msgs::TwistStamped &twist,
        const geometry_msgs::AccelStamped &accel,
        const airo_message::ReferenceStamped &ref,
        const sensor_msgs::BatteryState &battery_state);

    /**
     * @brief [핵심] 통합 MPC 메인 솔버 함수 (궤적 시퀀스 추적)
     * @param pose 현재 드론 위치 및 자세
     * @param twist 현재 선속도 및 각속도
     * @param accel 현재 선가속도
     * @param ref_preview N+1개 목표 궤적 시퀀스
     * @param battery_state 배터리 전압
     * @return mavros_msgs::ActuatorControl 최적 제어 [τx, τy, τz, thrust]
     */
    mavros_msgs::ActuatorControl solve(
        const geometry_msgs::PoseStamped &pose,
        const geometry_msgs::TwistStamped &twist,
        const geometry_msgs::AccelStamped &accel,
        const airo_message::ReferencePreview &ref_preview,
        const sensor_msgs::BatteryState &battery_state);

    /**
     * @brief 쿼터니언 → 오일러각 변환 (Roll, Pitch, Yaw)
     * @param quaternion ROS geometry_msgs::Quaternion
     * @return Eigen::Vector3d [φ, θ, ψ]
     */
    Eigen::Vector3d q2rpy(const geometry_msgs::Quaternion &quaternion);

    /**
     * @brief 오일러각 → 쿼터니언 변환
     * @param euler Eigen::Vector3d [φ, θ, ψ]
     * @return geometry_msgs::Quaternion
     */
    geometry_msgs::Quaternion rpy2q(const Eigen::Vector3d &euler);

    /**
     * @brief 추력 역모델 (가속도 → 정규화 추력)
     * @param a_z 목표 수직 가속도 [m/s²]
     * @param voltage 배터리 전압 [V]
     * @return 정규화 추력 [0, 1]
     */
    float inverse_thrust_model(const double &a_z, const float &voltage);
};

#endif // UNIFIED_MPC_H_
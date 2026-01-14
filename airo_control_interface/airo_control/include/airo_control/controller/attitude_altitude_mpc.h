#ifndef ATTITUDE_ALTITUDE_MPC_H
#define ATTITUDE_ALTITUDE_MPC_H

#include <iostream>
#include <vector>

// Acados 헤더
#include "acados/utils/print.h"
#include "acados_c/ocp_nlp_interface.h"
#include "acados_c/external_function_interface.h"
#include "acados/ocp_nlp/ocp_nlp_constraints_bgh.h"
#include "acados/ocp_nlp/ocp_nlp_cost_ls.h"

#include "blasfeo/include/blasfeo_d_aux.h"
#include "blasfeo/include/blasfeo_d_aux_ext_dep.h"

// Acados 생성 코드 헤더
#include "attitude_altitude_ocp_model/attitude_altitude_ocp_model.h"
#include "acados_solver_attitude_altitude_ocp.h"

// ROS 헤더
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <mavros_msgs/AttitudeTarget.h>
#include <mavros_msgs/ActuatorControl.h>
#include <std_msgs/Float64MultiArray.h>
#include <sensor_msgs/BatteryState.h>

// Eigen & TF
#include <eigen3/Eigen/Dense>
#include <tf/tf.h>

// 사용자 정의 메시지
#include "airo_message/ReferenceStamped.h"
#include "airo_message/ReferencePreview.h"

class ATTITUDE_ALTITUDE_MPC
{
private:
    // ========== 파라미터 구조체 ==========
    struct Param
    {
        bool pub_debug;
        bool enable_thrust_model;
        double mass;
        double hover_thrust;
        double min_thrust;
        double max_thrust;
        double max_torque_x;
        double max_torque_y;
        double max_torque_z;
        double max_phi;
        double max_theta;
        std::vector<double> diag_cost_x;
        std::vector<double> diag_cost_u;
        std::vector<double> diag_cost_xn;
    };

    // ========== Thrust Model 구조체 ==========
    struct ThrustModel
    {
        double mass;
        double K1;
        double K2;
        double K3;
    };

    // ========== 상태 및 제어 인덱스 ==========
    enum SystemStates
    {
        phi = 0,   // Roll 각
        theta = 1, // Pitch 각
        psi = 2,   // Yaw 각
        p = 3,     // Roll rate
        q = 4,     // Pitch rate
        r = 5,     // Yaw rate
        z = 6,     // 고도
        vz = 7     // 상승 속도
    };

    enum ControlInputs
    {
        thrust = 0,   // 총 추력 [N]
        torque_x = 1, // Roll 토크 [Nm]
        torque_y = 2, // Pitch 토크 [Nm]
        torque_z = 3  // Yaw 토크 [Nm]
    };

    // ========== 솔버 입출력 구조체 ==========
    struct SolverInput
    {
        double x0[ATTITUDE_ALTITUDE_OCP_NX];
        double yref[ATTITUDE_ALTITUDE_OCP_N + 1][ATTITUDE_ALTITUDE_OCP_NY];
    };

    struct SolverOutput
    {
        double u0[ATTITUDE_ALTITUDE_OCP_NU];
        double x1[ATTITUDE_ALTITUDE_OCP_NX];
        double status;
        double kkt_res;
        double cpu_time;
    };

    // ========== ROS 퍼블리셔 ==========
    ros::Publisher debug_pub;

    // ========== Acados 변수 ==========
    attitude_altitude_ocp_solver_capsule *attitude_altitude_mpc_capsule = attitude_altitude_ocp_acados_create_capsule();
    SolverInput acados_in;
    SolverOutput acados_out;
    int acados_status;

    // ========== 내부 상태 변수 ==========
    Eigen::Vector3d ref_euler;
    Eigen::Vector3d current_euler;

    double g = 9.80665; // [m/s²]

    // ========== Thrust Model ==========
    ThrustModel thrust_model;

    // ========== 추력 변환 함수 ==========
    float inverse_thrust_model(const double &thrust, const float &voltage);

public:
    Param param;

    // ========== 생성자 및 소멸자 ==========
    ATTITUDE_ALTITUDE_MPC(ros::NodeHandle &nh);
    ~ATTITUDE_ALTITUDE_MPC();

    // ========== 메인 솔버 함수 ==========
    /**
     * @brief 자세 + 고도 통합 MPC 솔버 (단일 목표)
     * @param current_pose 현재 위치/자세 (NEU 쿼터니언)
     * @param current_twist 현재 속도/각속도 (Body frame)
     * @param attitude_ref Position MPC가 계산한 목표 자세 (φ_cmd, θ_cmd, ψ_cmd)
     * @param z_ref 목표 고도 [m]
     * @param vz_ref 목표 상승 속도 [m/s]
     * @param battery_state 배터리 상태 (thrust model에 필요)
     * @return mavros_msgs::ActuatorControl 최적 제어 입력 [τx, τy, τz, T_normalized]
     */
    mavros_msgs::ActuatorControl solve(
        const geometry_msgs::PoseStamped &current_pose,
        const geometry_msgs::TwistStamped &current_twist,
        const mavros_msgs::AttitudeTarget &attitude_ref,
        double z_ref,
        double vz_ref,
        const sensor_msgs::BatteryState &battery_state);

    /**
     * @brief 자세 + 고도 통합 MPC 솔버 (Preview 버전)
     * @param current_pose 현재 위치/자세 (NEU 쿼터니언)
     * @param current_twist 현재 속도/각속도 (Body frame)
     * @param attitude_ref Position MPC가 계산한 목표 자세 (φ_cmd, θ_cmd, ψ_cmd)
     * @param ref_preview_z 고도 예측 궤적 (z, vz 시퀀스)
     * @param battery_state 배터리 상태 (thrust model에 필요)
     * @return mavros_msgs::ActuatorControl 최적 제어 입력 [τx, τy, τz, T_normalized]
     */
    mavros_msgs::ActuatorControl solve(
        const geometry_msgs::PoseStamped &current_pose,
        const geometry_msgs::TwistStamped &current_twist,
        const mavros_msgs::AttitudeTarget &attitude_ref,
        const airo_message::ReferencePreview &ref_preview_z,
        const sensor_msgs::BatteryState &battery_state);

    // ========== 유틸리티 함수 ==========
    bool set_intermediate_weights(const std::vector<double> &diag_weight_x,
                                  const std::vector<double> &diag_weight_u);
    bool set_terminal_weights(const std::vector<double> &diag_weight_xn);

    Eigen::Vector3d q2rpy(const geometry_msgs::Quaternion &quaternion);
    geometry_msgs::Quaternion rpy2q(const Eigen::Vector3d &euler);

    double get_hover_thrust() { return param.hover_thrust; }
    double get_max_thrust() { return param.max_thrust; }

    void pub_debug();
    void print_debug();
};

#endif // ATTITUDE_ALTITUDE_MPC_H
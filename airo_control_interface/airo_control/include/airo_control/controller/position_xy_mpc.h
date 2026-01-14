#ifndef POSITION_XY_MPC_H
#define POSITION_XY_MPC_H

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
#include "position_xy_ocp_model/position_xy_ocp_model.h"
#include "acados_solver_position_xy_ocp.h"

// ROS 헤더
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/AccelStamped.h>
#include <mavros_msgs/AttitudeTarget.h>
#include <std_msgs/Float64MultiArray.h>

// Eigen & TF
#include <eigen3/Eigen/Dense>
#include <tf/tf.h>

// 사용자 정의 메시지
#include "airo_message/ReferenceStamped.h"
#include "airo_message/ReferencePreview.h"

class POSITION_XY_MPC
{
private:
    // ========== 파라미터 구조체 ==========
    struct Param
    {
        bool pub_debug;
        bool enable_preview;
        double tau_phi;
        double tau_theta;
        double tau_psi;
        double max_phi;
        double max_theta;
        std::vector<double> diag_cost_x;
        std::vector<double> diag_cost_u;
        std::vector<double> diag_cost_xn;
    };

    // ========== 상태 및 제어 인덱스 ==========
    enum SystemStates
    {
        x = 0,    // North 위치
        y = 1,    // East 위치
        vx = 2,   // North 속도
        vy = 3,   // East 속도
        phi = 4,  // Roll 각
        theta = 5 // Pitch 각
    };

    enum ControlInputs
    {
        phi_cmd = 0,  // Roll 명령
        theta_cmd = 1 // Pitch 명령
    };

    // ========== 솔버 입출력 구조체 ==========
    struct SolverInput
    {
        double x0[POSITION_XY_OCP_NX];
        double yref[POSITION_XY_OCP_N + 1][POSITION_XY_OCP_NY];
    };

    struct SolverOutput
    {
        double u0[POSITION_XY_OCP_NU];
        double x1[POSITION_XY_OCP_NX];
        double status;
        double kkt_res;
        double cpu_time;
    };

    // ========== ROS 퍼블리셔 ==========
    ros::Publisher debug_pub;
    ros::Publisher attitude_target_pub;  // 로깅용 attitude_target 퍼블리셔

    // ========== Acados 변수 ==========
    position_xy_ocp_solver_capsule *position_xy_mpc_capsule = position_xy_ocp_acados_create_capsule();
    SolverInput acados_in;
    SolverOutput acados_out;
    double acados_param[POSITION_XY_OCP_N + 1][POSITION_XY_OCP_NP];
    int acados_status;

    // ========== 내부 상태 변수 ==========
    Eigen::Vector3d ref_euler;
    Eigen::Vector3d current_euler;
    Eigen::Vector3d target_euler;
    mavros_msgs::AttitudeTarget attitude_target;

public:
    Param param;

    // ========== 생성자 및 소멸자 ==========
    POSITION_XY_MPC(ros::NodeHandle &nh);
    ~POSITION_XY_MPC();

    // ========== 메인 솔버 함수 ==========
    /**
     * @brief 단일 목표점 기반 XY 위치 제어 솔버
     * @param current_pose 현재 위치/자세
     * @param current_twist 현재 속도
     * @param ref 목표 위치
     * @return mavros_msgs::AttitudeTarget 목표 자세 (φ_cmd, θ_cmd, ψ_cmd)
     */
    mavros_msgs::AttitudeTarget solve(
        const geometry_msgs::PoseStamped &current_pose,
        const geometry_msgs::TwistStamped &current_twist,
        const airo_message::ReferenceStamped &ref);

    /**
     * @brief 궤적 시퀀스 기반 XY 위치 제어 솔버
     * @param current_pose 현재 위치/자세
     * @param current_twist 현재 속도
     * @param ref_preview 목표 궤적 시퀀스
     * @return mavros_msgs::AttitudeTarget 목표 자세 (φ_cmd, θ_cmd, ψ_cmd)
     */
    mavros_msgs::AttitudeTarget solve(
        const geometry_msgs::PoseStamped &current_pose,
        const geometry_msgs::TwistStamped &current_twist,
        const airo_message::ReferencePreview &ref_preview);

    // ========== 유틸리티 함수 ==========
    bool set_intermediate_weights(const std::vector<double> &diag_weight_x,
                                  const std::vector<double> &diag_weight_u);
    bool set_terminal_weights(const std::vector<double> &diag_weight_xn);

    Eigen::Vector3d q2rpy(const geometry_msgs::Quaternion &quaternion);
    geometry_msgs::Quaternion rpy2q(const Eigen::Vector3d &euler);

    void pub_debug();
    void print_debug();
};

#endif // POSITION_XY_MPC_H
#ifndef ATTITUDE_MPC_H_
#define ATTITUDE_MPC_H_

#include <iostream>

// Acados 관련 헤더
#include "acados/utils/print.h"
#include "acados_c/ocp_nlp_interface.h" // acados/include/acados_c 에 있다
#include "acados_c/external_function_interface.h"
#include "acados/ocp_nlp/ocp_nlp_constraints_bgh.h" // acados/acados/ocp_nlp 에 있다
#include "acados/ocp_nlp/ocp_nlp_cost_ls.h"

#include "blasfeo/include/blasfeo_d_aux.h" // acados/external/blasfeo/include 에 있다
#include "blasfeo/include/blasfeo_d_aux_ext_dep.h"

// Acados가 생성한 모델 및 솔버 헤더
#include "attitude_ocp_model/attitude_ocp_model.h"
#include "acados_solver_attitude_ocp.h"

// ROS 기본 헤더 및 메시지 타입
#include <ros/ros.h>
#include <mavros_msgs/AttitudeTarget.h>
#include <mavros_msgs/ActuatorControl.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>

// TF2 및 Eigen (쿼터니언 <-> 오일러 변환을 위해 필요)
#include <tf/tf.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <geometry_msgs/AccelStamped.h>
#include <mavros_msgs/AttitudeTarget.h>
#include <sensor_msgs/BatteryState.h>
#include <airo_message/ReferenceStamped.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float64MultiArray.h>
#include <eigen3/Eigen/Dense>

class ATTITUDE_MPC{
    private:
        struct Param
        {
            bool pub_debug;                                             // 디버그 메시지 발행 여부
            double max_torque_x;                                        // X축 최대 토크 (정규화에 사용)
            double max_torque_y;                                        // Y축 최대 토크
            double max_torque_z;                                        // Z축 최대 토크
            std::vector<double> diag_cost_x, diag_cost_u, diag_cost_xn; // 비용 함수 가중치
        };

        enum SystemStates
        {
            phi = 0,
            theta = 1,
            psi = 2,
            p = 3,
            q = 4,
            r = 5
        };

        enum ControlInputs
        {
            torque_x = 0,
            torque_y = 1,
            torque_z = 2
        };

        struct SolverInput
        {
            double x0[ATTITUDE_OCP_NX];
            double yref[ATTITUDE_OCP_N + 1][ATTITUDE_OCP_NY];
        };

        struct SolverOutput
        {
            double u0[ATTITUDE_OCP_NU];
            double status, kkt_res, cpu_time;
        };

        ros::Publisher debug_attitude_pub;

        // Acados variables
        /*

            attitude_mpc_capsule 솔버의 모든 내부 상태, 설정, 알고리즘, 메모리 공간 등을 포함하고 관리하는 C 구조체, 이 함수(attitude_ocp_acados_create_capsule)는 Acados가 생성해준 함수로
        */
        attitude_ocp_solver_capsule *attitude_mpc_capsule = attitude_ocp_acados_create_capsule();
        SolverInput acados_in;
        SolverOutput acados_out;
        int acados_status;

        Eigen::Vector3d ref_euler, current_euler, target_torque;

    public:
        Param param;
        ATTITUDE_MPC(ros::NodeHandle &);
        /**
         * @brief 소멸자: 할당된 Acados 캡슐 메모리를 해제합니다.
         */
        ~ATTITUDE_MPC();

        void pub_debug();
        void print_debug();
        bool set_intermediate_weights(const std::vector<double> &, const std::vector<double> &);
        bool set_terminal_weights(const std::vector<double> &);

        /**
         * @brief [핵심] 자세 제어 메인 솔버 함수
         * @param pose 현재 드론의 자세 (쿼터니언)
         * @param twist 현재 드론의 각속도
         * @param attitude_ref 위치 제어기가 생성한 목표 자세(AttitudeTarget)
         * @return mavros_msgs::ActuatorControl 계산된 최적 토크 명령 (추력 값은 포함되지 않음)
         */
        mavros_msgs::ActuatorControl solve(const geometry_msgs::PoseStamped &pose, const geometry_msgs::TwistStamped &twist, const mavros_msgs::AttitudeTarget &attitude_ref);

        /**
         * @brief geometry_msgs::Quaternion을 Eigen::Vector3d 형태의 Roll, Pitch, Yaw로 변환합니다.
         * @note BASE_CONTROLLER에서 상속받지 않으므로, 클래스 내에 직접 구현합니다.
         */
        Eigen::Vector3d q2rpy(const geometry_msgs::Quaternion &quaternion);
        geometry_msgs::Quaternion rpy2q(const Eigen::Vector3d &);

        // mavros_msgs::AttitudeTarget solve(const geometry_msgs::PoseStamped&, const geometry_msgs::TwistStamped&, const geometry_msgs::AccelStamped&, const airo_message::ReferenceStamped&, const sensor_msgs::BatteryState& battery_state);
        // mavros_msgs::AttitudeTarget solve(const geometry_msgs::PoseStamped&, const geometry_msgs::TwistStamped&, const geometry_msgs::AccelStamped&, const airo_message::ReferencePreview&, const sensor_msgs::BatteryState& battery_state);
};

#endif
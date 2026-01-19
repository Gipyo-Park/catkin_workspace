#include "airo_control/controller/position_xy_mpc.h"

// ==================== 생성자 ====================
POSITION_XY_MPC::POSITION_XY_MPC(ros::NodeHandle &nh)
{
    // ========== YAML 파라미터 로드 ==========
    nh.getParam("airo_control_node/position_xy_mpc/pub_debug", param.pub_debug);
    nh.getParam("airo_control_node/position_xy_mpc/enable_preview", param.enable_preview);
    nh.getParam("airo_control_node/position_xy_mpc/tau_phi", param.tau_phi);
    nh.getParam("airo_control_node/position_xy_mpc/tau_theta", param.tau_theta);
    nh.getParam("airo_control_node/position_xy_mpc/tau_psi", param.tau_psi);
    nh.getParam("airo_control_node/position_xy_mpc/max_phi", param.max_phi);
    nh.getParam("airo_control_node/position_xy_mpc/max_theta", param.max_theta);
    nh.getParam("airo_control_node/position_xy_mpc/diag_cost_x", param.diag_cost_x);
    nh.getParam("airo_control_node/position_xy_mpc/diag_cost_u", param.diag_cost_u);
    nh.getParam("airo_control_node/position_xy_mpc/diag_cost_xn", param.diag_cost_xn);

    // ========== 퍼블리셔 설정 ==========
    debug_pub = nh.advertise<std_msgs::Float64MultiArray>("/airo_control/position_xy_mpc/debug", 1);
    attitude_target_pub = nh.advertise<mavros_msgs::AttitudeTarget>("/airo_control/position_xy_mpc/attitude_target", 1);

    // ========== Acados 솔버 초기화 ==========
    int create_status = position_xy_ocp_acados_create(position_xy_mpc_capsule);
    if (create_status != 0)
    {
        ROS_ERROR_STREAM("[Position XY MPC] acados_create() returned status " << create_status << ". Exiting.");
        exit(1);
    }
    ROS_INFO("[Position XY MPC] Solver initialized. Limits: φ=±%.2f rad, θ=±%.2f rad",
             param.max_phi, param.max_theta);

    // 입출력 변수 초기화
    for (unsigned int i = 0; i < POSITION_XY_OCP_NU; i++)
        acados_out.u0[i] = 0.0;
    for (unsigned int i = 0; i < POSITION_XY_OCP_NX; i++)
        acados_in.x0[i] = 0.0;

    // 비용 함수 가중치 설정
    set_intermediate_weights(param.diag_cost_x, param.diag_cost_u);
    set_terminal_weights(param.diag_cost_xn);
}

// ==================== 소멸자 ====================
POSITION_XY_MPC::~POSITION_XY_MPC()
{
    position_xy_ocp_acados_free(position_xy_mpc_capsule);
    // position_xy_ocp_acados_free_capsule(position_xy_mpc_capsule);
}

// ==================== 단일 목표 솔버 ====================
mavros_msgs::AttitudeTarget POSITION_XY_MPC::solve(
    const geometry_msgs::PoseStamped &current_pose,
    const geometry_msgs::TwistStamped &current_twist,
    const airo_message::ReferenceStamped &ref)
{
    // 단일 목표를 예측 구간 길이만큼 복사하여 정적 궤적 생성
    airo_message::ReferencePreview ref_preview;
    ref_preview.header = ref.header;
    ref_preview.ref_preview.resize(POSITION_XY_OCP_N + 1);
    for (int i = 0; i < POSITION_XY_OCP_N + 1; i++)
    {
        ref_preview.ref_preview[i].pose = ref.ref.pose;
        ref_preview.ref_preview[i].twist = ref.ref.twist;
    }
    return solve(current_pose, current_twist, ref_preview);
}

// ==================== 궤적 시퀀스 솔버 (메인) ====================
mavros_msgs::AttitudeTarget POSITION_XY_MPC::solve(
    const geometry_msgs::PoseStamped &current_pose,
    const geometry_msgs::TwistStamped &current_twist,
    const airo_message::ReferencePreview &ref_preview)
{
    // ========== 1. 목표 자세 추출 (Yaw용) ==========
    ref_euler = q2rpy(ref_preview.ref_preview[0].pose.orientation);

    // ========== 2. 참조 궤적 설정 (yref) ==========
    for (int i = 0; i < POSITION_XY_OCP_N + 1; i++)
    {
        // 상태 목표: [x, y, vx, vy, φ, θ]
        acados_in.yref[i][SystemStates::x] = ref_preview.ref_preview[i].pose.position.x;
        acados_in.yref[i][SystemStates::y] = ref_preview.ref_preview[i].pose.position.y;
        acados_in.yref[i][SystemStates::vx] = ref_preview.ref_preview[i].twist.linear.x;
        acados_in.yref[i][SystemStates::vy] = ref_preview.ref_preview[i].twist.linear.y;
        acados_in.yref[i][SystemStates::phi] = 0.0;   // 목표 Roll = 0
        acados_in.yref[i][SystemStates::theta] = 0.0; // 목표 Pitch = 0

        // 제어 입력 목표: [φ_cmd, θ_cmd]
        acados_in.yref[i][POSITION_XY_OCP_NX + ControlInputs::phi_cmd] = 0.0;
        acados_in.yref[i][POSITION_XY_OCP_NX + ControlInputs::theta_cmd] = 0.0;

        // 중간 스텝 목표값 설정
        if (i < POSITION_XY_OCP_N)
        {
            ocp_nlp_cost_model_set(position_xy_mpc_capsule->nlp_config, position_xy_mpc_capsule->nlp_dims,
                                   position_xy_mpc_capsule->nlp_in, i, "yref", acados_in.yref[i]);
        }
    }

    // 종단 스텝 목표값 설정 (상태만, 6차원)
    double yref_e[POSITION_XY_OCP_NX];
    yref_e[SystemStates::x] = ref_preview.ref_preview[POSITION_XY_OCP_N].pose.position.x;
    yref_e[SystemStates::y] = ref_preview.ref_preview[POSITION_XY_OCP_N].pose.position.y;
    yref_e[SystemStates::vx] = ref_preview.ref_preview[POSITION_XY_OCP_N].twist.linear.x;
    yref_e[SystemStates::vy] = ref_preview.ref_preview[POSITION_XY_OCP_N].twist.linear.y;
    yref_e[SystemStates::phi] = 0.0;
    yref_e[SystemStates::theta] = 0.0;
    ocp_nlp_cost_model_set(position_xy_mpc_capsule->nlp_config, position_xy_mpc_capsule->nlp_dims,
                           position_xy_mpc_capsule->nlp_in, POSITION_XY_OCP_N, "yref", yref_e);

    // ========== 3. 초기 상태 설정 (x0) ==========
    current_euler = q2rpy(current_pose.pose.orientation);
    acados_in.x0[SystemStates::x] = current_pose.pose.position.x;
    acados_in.x0[SystemStates::y] = current_pose.pose.position.y;
    acados_in.x0[SystemStates::vx] = current_twist.twist.linear.x;
    acados_in.x0[SystemStates::vy] = current_twist.twist.linear.y;
    acados_in.x0[SystemStates::phi] = current_euler.x();
    acados_in.x0[SystemStates::theta] = current_euler.y();

    // 초기 상태 제약 설정
    ocp_nlp_constraints_model_set(position_xy_mpc_capsule->nlp_config, position_xy_mpc_capsule->nlp_dims,
                                  position_xy_mpc_capsule->nlp_in, 0, "lbx", acados_in.x0);
    ocp_nlp_constraints_model_set(position_xy_mpc_capsule->nlp_config, position_xy_mpc_capsule->nlp_dims,
                                  position_xy_mpc_capsule->nlp_in, 0, "ubx", acados_in.x0);

    // ========== 4. 제어 입력 제약 설정 ==========
    double lbu[POSITION_XY_OCP_NU] = {-param.max_phi, -param.max_theta};
    double ubu[POSITION_XY_OCP_NU] = {param.max_phi, param.max_theta};
    for (int i = 0; i < POSITION_XY_OCP_N; i++)
    {
        ocp_nlp_constraints_model_set(position_xy_mpc_capsule->nlp_config, position_xy_mpc_capsule->nlp_dims,
                                      position_xy_mpc_capsule->nlp_in, i, "lbu", lbu);
        ocp_nlp_constraints_model_set(position_xy_mpc_capsule->nlp_config, position_xy_mpc_capsule->nlp_dims,
                                      position_xy_mpc_capsule->nlp_in, i, "ubu", ubu);
    }

    // ========== 5. 파라미터 설정 ==========
    for (int i = 0; i < POSITION_XY_OCP_N + 1; i++)
    {
        acados_param[i][0] = param.tau_phi;
        acados_param[i][1] = param.tau_theta;

        // Yaw 예측 (1차 지연 모델)
        if (i == 0)
        {
            acados_param[i][2] = current_euler.z();
        }
        else
        {
            Eigen::Vector3d dummy_euler = q2rpy(ref_preview.ref_preview[i - 1].pose.orientation);
            // Yaw 래핑 처리
            if (dummy_euler.z() - acados_param[i - 1][2] > M_PI)
            {
                dummy_euler.z() -= 2 * M_PI;
            }
            else if (dummy_euler.z() - acados_param[i - 1][2] < -M_PI)
            {
                dummy_euler.z() += 2 * M_PI;
            }
            acados_param[i][2] = acados_param[i - 1][2] +
                                 (1.0 / POSITION_XY_OCP_N) * (dummy_euler.z() - acados_param[i - 1][2]) / param.tau_psi;
        }
        position_xy_ocp_acados_update_params(position_xy_mpc_capsule, i, acados_param[i], POSITION_XY_OCP_NP);
    }

    // ========== 6. OCP 풀이 ==========
    acados_status = position_xy_ocp_acados_solve(position_xy_mpc_capsule);

    if (acados_status != 0)
    {
        ROS_WARN_STREAM_THROTTLE(1.0, "[Position XY MPC] Solver returned status " << acados_status);
    }
    else
    {
        double tmp_cpu_time = 0.0;
        ocp_nlp_get(position_xy_mpc_capsule->nlp_config, position_xy_mpc_capsule->nlp_solver, "time_tot", &tmp_cpu_time);
        ROS_INFO_THROTTLE(1.0, "[Position XY MPC] Solved OK, KKT=%.2e, Time=%.3fms",
                          (double)position_xy_mpc_capsule->nlp_out->inf_norm_res, tmp_cpu_time * 1000.0);
    }

    // 솔버 출력 저장
    acados_out.status = acados_status;
    acados_out.kkt_res = (double)position_xy_mpc_capsule->nlp_out->inf_norm_res;
    ocp_nlp_get(position_xy_mpc_capsule->nlp_config, position_xy_mpc_capsule->nlp_solver, "time_tot", &acados_out.cpu_time);

    // 최적 제어 입력 추출
    ocp_nlp_out_get(position_xy_mpc_capsule->nlp_config, position_xy_mpc_capsule->nlp_dims,
                    position_xy_mpc_capsule->nlp_out, 0, "u", (void *)acados_out.u0);

    // ========== 7. 출력 메시지 생성 ==========
    target_euler.x() = acados_out.u0[ControlInputs::phi_cmd];
    target_euler.y() = acados_out.u0[ControlInputs::theta_cmd];
    target_euler.z() = ref_euler.z(); // Yaw는 목표값 그대로 전달

    attitude_target.orientation = rpy2q(target_euler);
    // thrust는 여기서 설정하지 않음 (Inner MPC에서 처리)

    if (param.pub_debug)
    {
        pub_debug();
        ROS_INFO_THROTTLE(5.0, "[Position XY MPC] Current Control input Limits: [ roll angle (rad) = %.2f, pitch angle (rad) = %.2f]", param.max_phi, param.max_theta);
        ROS_INFO_THROTTLE(1.0, "[Position XY MPC] roll angle (rad) = %f, pitch angle (rad) = %f, yaw angle (rad) = %f", acados_out.u0[0], acados_out.u0[1], ref_euler.z());
    }

    return attitude_target;
}


// ==================== 중간 스텝 가중치 설정 ====================
bool POSITION_XY_MPC::set_intermediate_weights(
    const std::vector<double> &diag_weight_x,
    const std::vector<double> &diag_weight_u)
{
    if (diag_weight_x.size() != POSITION_XY_OCP_NX ||
        diag_weight_u.size() != POSITION_XY_OCP_NU)
    {
        ROS_ERROR("[Position XY MPC] Invalid weight vector size");
        return false;
    }

    // W = diag(Q, R) 생성
    const int ny = POSITION_XY_OCP_NX + POSITION_XY_OCP_NU;
    double w[ny * ny] = {0};

    // Q 블록 (상태 가중치)
    for (int j = 0; j < POSITION_XY_OCP_NX; j++)
    {
        w[j + ny * j] = diag_weight_x[j];
    }

    // R 블록 (제어 가중치)
    for (int j = 0; j < POSITION_XY_OCP_NU; j++)
    {
        w[(POSITION_XY_OCP_NX + j) + ny * (POSITION_XY_OCP_NX + j)] = diag_weight_u[j];
    }

    // 모든 중간 스텝에 적용
    for (int i = 0; i < POSITION_XY_OCP_N; i++)
    {
        ocp_nlp_cost_model_set(position_xy_mpc_capsule->nlp_config, position_xy_mpc_capsule->nlp_dims,
                               position_xy_mpc_capsule->nlp_in, i, "W", w);
    }
    return true;
}

// ==================== 종단 스텝 가중치 설정 ====================
bool POSITION_XY_MPC::set_terminal_weights(const std::vector<double> &diag_weight_xn)
{
    if (diag_weight_xn.size() != POSITION_XY_OCP_NX)
    {
        ROS_ERROR("[Position XY MPC] Invalid terminal weight vector size");
        return false;
    }

    // P = diag(weight_xn) 생성
    double w_n[POSITION_XY_OCP_NX * POSITION_XY_OCP_NX] = {0};

    for (int j = 0; j < POSITION_XY_OCP_NX; j++)
    {
        w_n[j + POSITION_XY_OCP_NX * j] = diag_weight_xn[j];
    }

    ocp_nlp_cost_model_set(position_xy_mpc_capsule->nlp_config, position_xy_mpc_capsule->nlp_dims,
                           position_xy_mpc_capsule->nlp_in, POSITION_XY_OCP_N, "W", w_n);
    return true;
}

// ==================== 쿼터니언 → 오일러 변환 ====================
Eigen::Vector3d POSITION_XY_MPC::q2rpy(const geometry_msgs::Quaternion &quaternion)
{
    tf::Quaternion tf_quaternion;
    Eigen::Vector3d euler;
    tf::quaternionMsgToTF(quaternion, tf_quaternion);
    tf::Matrix3x3(tf_quaternion).getRPY(euler.x(), euler.y(), euler.z());
    return euler;
}

// ==================== 오일러 → 쿼터니언 변환 ====================
geometry_msgs::Quaternion POSITION_XY_MPC::rpy2q(const Eigen::Vector3d &euler)
{
    tf::Quaternion tf_quaternion;
    tf_quaternion.setRPY(euler.x(), euler.y(), euler.z());
    geometry_msgs::Quaternion quaternion;
    tf::quaternionTFToMsg(tf_quaternion, quaternion);
    return quaternion;
}

// ==================== 디버그 메시지 발행 ====================
void POSITION_XY_MPC::pub_debug()
{
    std_msgs::Float64MultiArray debug_msg;
    debug_msg.layout.dim.push_back(std_msgs::MultiArrayDimension());
    debug_msg.layout.dim[0].size = 3;
    debug_msg.layout.dim[0].stride = 1;
    debug_msg.data.clear();
    debug_msg.data.push_back(acados_out.status);
    debug_msg.data.push_back(acados_out.kkt_res);
    debug_msg.data.push_back(acados_out.cpu_time);
    debug_pub.publish(debug_msg);
}

// ==================== 콘솔 디버그 출력 ====================
void POSITION_XY_MPC::print_debug()
{
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "------------------ POSITION XY MPC DEBUG ------------------" << std::endl;
    std::cout << "x_ref:   " << acados_in.yref[0][SystemStates::x]
              << "\ty_ref:   " << acados_in.yref[0][SystemStates::y] << std::endl;
    std::cout << "x_gt:    " << acados_in.x0[SystemStates::x]
              << "\ty_gt:    " << acados_in.x0[SystemStates::y] << std::endl;
    std::cout << "vx_ref:  " << acados_in.yref[0][SystemStates::vx]
              << "\tvy_ref:  " << acados_in.yref[0][SystemStates::vy] << std::endl;
    std::cout << "vx_gt:   " << acados_in.x0[SystemStates::vx]
              << "\tvy_gt:   " << acados_in.x0[SystemStates::vy] << std::endl;
    std::cout << "phi_cmd: " << target_euler.x()
              << "\ttheta_cmd: " << target_euler.y()
              << "\tpsi_cmd: " << target_euler.z() << std::endl;
    std::cout << "phi_gt:  " << current_euler.x()
              << "\ttheta_gt:  " << current_euler.y()
              << "\tpsi_gt:  " << current_euler.z() << std::endl;
    std::cout << "status:  " << acados_out.status
              << "\tkkt_res: " << acados_out.kkt_res
              << "\tcpu_time: " << acados_out.cpu_time * 1000.0 << " ms" << std::endl;
    std::cout << "------------------------------------------------------------" << std::endl;
}
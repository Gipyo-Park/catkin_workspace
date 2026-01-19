#include "airo_control/controller/attitude_altitude_mpc.h"

// ==================== 생성자 ====================
ATTITUDE_ALTITUDE_MPC::ATTITUDE_ALTITUDE_MPC(ros::NodeHandle &nh)
{
    // ========== YAML 파라미터 로드 ==========
    nh.getParam("airo_control_node/attitude_altitude_mpc/pub_debug", param.pub_debug);
    nh.getParam("airo_control_node/attitude_altitude_mpc/mass", param.mass);
    nh.getParam("airo_control_node/attitude_altitude_mpc/enable_thrust_model", param.enable_thrust_model);
    nh.getParam("airo_control_node/attitude_altitude_mpc/hover_thrust", param.hover_thrust);
    nh.getParam("airo_control_node/attitude_altitude_mpc/min_thrust", param.min_thrust);
    nh.getParam("airo_control_node/attitude_altitude_mpc/max_thrust", param.max_thrust);
    nh.getParam("airo_control_node/attitude_altitude_mpc/max_torque_x", param.max_torque_x);
    nh.getParam("airo_control_node/attitude_altitude_mpc/max_torque_y", param.max_torque_y);
    nh.getParam("airo_control_node/attitude_altitude_mpc/max_torque_z", param.max_torque_z);
    nh.getParam("airo_control_node/attitude_altitude_mpc/max_phi", param.max_phi);
    nh.getParam("airo_control_node/attitude_altitude_mpc/max_theta", param.max_theta);
    nh.getParam("airo_control_node/attitude_altitude_mpc/diag_cost_x", param.diag_cost_x);
    nh.getParam("airo_control_node/attitude_altitude_mpc/diag_cost_u", param.diag_cost_u);
    nh.getParam("airo_control_node/attitude_altitude_mpc/diag_cost_xn", param.diag_cost_xn);

    if (param.enable_thrust_model)
    {
        nh.getParam("airo_control_node/thrust_model/mass", thrust_model.mass);
        nh.getParam("airo_control_node/thrust_model/K1", thrust_model.K1);
        nh.getParam("airo_control_node/thrust_model/K2", thrust_model.K2);
        nh.getParam("airo_control_node/thrust_model/K3", thrust_model.K3);
    }

    // ========== 퍼블리셔 설정 ==========
    debug_pub = nh.advertise<std_msgs::Float64MultiArray>("/airo_control/attitude_altitude_mpc/debug", 1);

    // ========== Acados 솔버 초기화 ==========
    int create_status = attitude_altitude_ocp_acados_create(attitude_altitude_mpc_capsule);
    if (create_status != 0)
    {
        ROS_ERROR_STREAM("[Attitude+Altitude MPC] acados_create() returned status "
                         << create_status << ". Exiting.");
        exit(1);
    }

    ROS_INFO("[Attitude+Altitude MPC] Solver initialized.");
    ROS_INFO("  Thrust: [%.2f, %.2f] N, Hover: %.2f N",
             param.min_thrust, param.max_thrust, param.hover_thrust);
    ROS_INFO("  Torque: ±[%.2f, %.2f, %.2f] Nm",
             param.max_torque_x, param.max_torque_y, param.max_torque_z);
    ROS_INFO("  Attitude: ±%.2f rad (±%.1f deg)",
             param.max_phi, param.max_phi * 180.0 / M_PI);

    // 입출력 변수 초기화
    for (unsigned int i = 0; i < ATTITUDE_ALTITUDE_OCP_NU; i++)
        acados_out.u0[i] = 0.0;
    for (unsigned int i = 0; i < ATTITUDE_ALTITUDE_OCP_NX; i++)
        acados_in.x0[i] = 0.0;

    // 비용 함수 가중치 설정
    set_intermediate_weights(param.diag_cost_x, param.diag_cost_u);
    set_terminal_weights(param.diag_cost_xn);
}

// ==================== 소멸자 ====================
ATTITUDE_ALTITUDE_MPC::~ATTITUDE_ALTITUDE_MPC()
{
    attitude_altitude_ocp_acados_free(attitude_altitude_mpc_capsule);
    // attitude_altitude_ocp_acados_free_capsule(attitude_altitude_mpc_capsule);
}

// ==================== 단일 목표 솔버 (Wrapper) ====================
mavros_msgs::ActuatorControl ATTITUDE_ALTITUDE_MPC::solve(
    const geometry_msgs::PoseStamped &current_pose,
    const geometry_msgs::TwistStamped &current_twist,
    const mavros_msgs::AttitudeTarget &attitude_ref,
    double z_ref,
    double vz_ref,
    const sensor_msgs::BatteryState &battery_state)
{
    // 단일 목표를 예측 구간 길이만큼 복사하여 정적 궤적 생성
    airo_message::ReferencePreview ref_preview_z;
    ref_preview_z.header.stamp = ros::Time::now();
    ref_preview_z.ref_preview.resize(ATTITUDE_ALTITUDE_OCP_N + 1);
    
    for (int i = 0; i < ATTITUDE_ALTITUDE_OCP_N + 1; i++)
    {
        ref_preview_z.ref_preview[i].pose.position.z = z_ref;
        ref_preview_z.ref_preview[i].twist.linear.z = vz_ref;
    }
    
    return solve(current_pose, current_twist, attitude_ref, ref_preview_z, battery_state);
}

// ==================== 메인 솔버 함수 (Preview 버전) ====================
mavros_msgs::ActuatorControl ATTITUDE_ALTITUDE_MPC::solve(
    const geometry_msgs::PoseStamped &current_pose,
    const geometry_msgs::TwistStamped &current_twist,
    const mavros_msgs::AttitudeTarget &attitude_ref,
    const airo_message::ReferencePreview &ref_preview_z,
    const sensor_msgs::BatteryState &battery_state)
{
    // ========== 1. 목표값 추출 ==========
    ref_euler = q2rpy(attitude_ref.orientation);

    // ========== 2. 중간 스텝 목표값 설정 (k=0~N-1) ==========
    for (int i = 0; i < ATTITUDE_ALTITUDE_OCP_N; i++)
    {
        // 상태 목표: [φ, θ, ψ, p, q, r, z, vz]
        acados_in.yref[i][SystemStates::phi] = ref_euler.x();   // Position MPC의 φ_cmd
        acados_in.yref[i][SystemStates::theta] = ref_euler.y(); // Position MPC의 θ_cmd
        acados_in.yref[i][SystemStates::psi] = ref_euler.z();   // 목표 Yaw
        acados_in.yref[i][SystemStates::p] = 0.0;               // 목표 Roll rate = 0
        acados_in.yref[i][SystemStates::q] = 0.0;               // 목표 Pitch rate = 0
        acados_in.yref[i][SystemStates::r] = 0.0;               // 목표 Yaw rate = 0
        
        // ✅ 수정: 예측 구간 전체 사용
        acados_in.yref[i][SystemStates::z] = ref_preview_z.ref_preview[i].pose.position.z;
        acados_in.yref[i][SystemStates::vz] = ref_preview_z.ref_preview[i].twist.linear.z;

        // 제어 입력 목표: [T, τx, τy, τz]
        // Thrust 목표는 hover thrust (평형점 근처)
        acados_in.yref[i][ATTITUDE_ALTITUDE_OCP_NX + ControlInputs::thrust] = param.mass * g;
        acados_in.yref[i][ATTITUDE_ALTITUDE_OCP_NX + ControlInputs::torque_x] = 0.0;
        acados_in.yref[i][ATTITUDE_ALTITUDE_OCP_NX + ControlInputs::torque_y] = 0.0;
        acados_in.yref[i][ATTITUDE_ALTITUDE_OCP_NX + ControlInputs::torque_z] = 0.0;

        // Acados에 목표값 전달
        ocp_nlp_cost_model_set(attitude_altitude_mpc_capsule->nlp_config, attitude_altitude_mpc_capsule->nlp_dims,
                               attitude_altitude_mpc_capsule->nlp_in, i, "yref", acados_in.yref[i]);
    }

    // ========== 3. 종단 스텝 목표값 설정 (k=N) ==========
    double yref_e[ATTITUDE_ALTITUDE_OCP_NX];
    yref_e[SystemStates::phi] = ref_euler.x();
    yref_e[SystemStates::theta] = ref_euler.y();
    yref_e[SystemStates::psi] = ref_euler.z();
    yref_e[SystemStates::p] = 0.0;
    yref_e[SystemStates::q] = 0.0;
    yref_e[SystemStates::r] = 0.0;
    
    // ✅ 수정: 마지막 지점 사용
    yref_e[SystemStates::z] = ref_preview_z.ref_preview[ATTITUDE_ALTITUDE_OCP_N].pose.position.z;
    yref_e[SystemStates::vz] = ref_preview_z.ref_preview[ATTITUDE_ALTITUDE_OCP_N].twist.linear.z;
    
    ocp_nlp_cost_model_set(attitude_altitude_mpc_capsule->nlp_config, attitude_altitude_mpc_capsule->nlp_dims,
                           attitude_altitude_mpc_capsule->nlp_in, ATTITUDE_ALTITUDE_OCP_N, "yref", yref_e);

    // ========== 4. 초기 상태 설정 (x0) ==========
    current_euler = q2rpy(current_pose.pose.orientation);
    acados_in.x0[SystemStates::phi] = current_euler.x();
    acados_in.x0[SystemStates::theta] = current_euler.y();
    acados_in.x0[SystemStates::psi] = current_euler.z();
    acados_in.x0[SystemStates::p] = current_twist.twist.angular.x;
    acados_in.x0[SystemStates::q] = current_twist.twist.angular.y;
    acados_in.x0[SystemStates::r] = current_twist.twist.angular.z;
    acados_in.x0[SystemStates::z] = current_pose.pose.position.z;
    acados_in.x0[SystemStates::vz] = current_twist.twist.linear.z;

    // 초기 상태 제약: x(0) = x0 (등호 제약)
    ocp_nlp_constraints_model_set(attitude_altitude_mpc_capsule->nlp_config, attitude_altitude_mpc_capsule->nlp_dims,
                                  attitude_altitude_mpc_capsule->nlp_in, 0, "lbx", acados_in.x0);
    ocp_nlp_constraints_model_set(attitude_altitude_mpc_capsule->nlp_config, attitude_altitude_mpc_capsule->nlp_dims,
                                  attitude_altitude_mpc_capsule->nlp_in, 0, "ubx", acados_in.x0);

    // ========== 5. 제어 입력 제약 설정 ==========
    double lbu[ATTITUDE_ALTITUDE_OCP_NU] = {
        param.min_thrust,
        -param.max_torque_x,
        -param.max_torque_y,
        -param.max_torque_z};
    double ubu[ATTITUDE_ALTITUDE_OCP_NU] = {
        param.max_thrust,
        param.max_torque_x,
        param.max_torque_y,
        param.max_torque_z};
    for (int i = 0; i < ATTITUDE_ALTITUDE_OCP_N; i++)
    {
        ocp_nlp_constraints_model_set(attitude_altitude_mpc_capsule->nlp_config, attitude_altitude_mpc_capsule->nlp_dims,
                                      attitude_altitude_mpc_capsule->nlp_in, i, "lbu", lbu);
        ocp_nlp_constraints_model_set(attitude_altitude_mpc_capsule->nlp_config, attitude_altitude_mpc_capsule->nlp_dims,
                                      attitude_altitude_mpc_capsule->nlp_in, i, "ubu", ubu);
    }

    // ========== 6. OCP 풀이 ==========
    acados_status = attitude_altitude_ocp_acados_solve(attitude_altitude_mpc_capsule);

    if (acados_status != 0)
    {
        ROS_WARN_STREAM_THROTTLE(1.0, "[Attitude+Altitude MPC] Solver status "
                                          << acados_status << " (non-zero indicates issue)");
        print_debug();
    }
    else
    {
        double tmp_cpu_time = 0.0;
        ocp_nlp_get(attitude_altitude_mpc_capsule->nlp_config, attitude_altitude_mpc_capsule->nlp_solver, "time_tot", &tmp_cpu_time);
        ROS_INFO_THROTTLE(1.0, "[Attitude+Altitude MPC] OK, KKT=%.2e, T=%.3fms, z_err=%.3f",
                          (double)attitude_altitude_mpc_capsule->nlp_out->inf_norm_res,
                          tmp_cpu_time * 1000.0,
                          ref_preview_z.ref_preview[0].pose.position.z - acados_in.x0[SystemStates::z]);
    }

    // 솔버 상태 정보 저장
    acados_out.status = acados_status;
    acados_out.kkt_res = (double)attitude_altitude_mpc_capsule->nlp_out->inf_norm_res;
    ocp_nlp_get(attitude_altitude_mpc_capsule->nlp_config, attitude_altitude_mpc_capsule->nlp_solver, "time_tot", &acados_out.cpu_time);

    // 최적 제어 입력 추출
    ocp_nlp_out_get(attitude_altitude_mpc_capsule->nlp_config, attitude_altitude_mpc_capsule->nlp_dims,
                    attitude_altitude_mpc_capsule->nlp_out, 0, "u", (void *)acados_out.u0);

    // ========== 7. ActuatorControl 메시지 생성 ==========
    // NEU로 계산 → NED 출력 변환 (pitch, yaw 토크 부호 반전)
    mavros_msgs::ActuatorControl actuator_cmd;
    actuator_cmd.header.stamp = ros::Time::now();
    actuator_cmd.group_mix = 0;

    // 토크 출력 (NEU → NED 변환)
    actuator_cmd.controls[0] = acados_out.u0[ControlInputs::torque_x] / param.max_torque_x;  // Roll τx
    actuator_cmd.controls[1] = -acados_out.u0[ControlInputs::torque_y] / param.max_torque_y; // Pitch τy (반전)
    actuator_cmd.controls[2] = -acados_out.u0[ControlInputs::torque_z] / param.max_torque_z; // Yaw τz (반전)

    // 추력 명령 (정규화)
    float thrust_normalized = inverse_thrust_model(acados_out.u0[ControlInputs::thrust], battery_state.voltage);
    actuator_cmd.controls[3] = -1 * thrust_normalized;

    if (param.pub_debug)
    {
        pub_debug();
        ROS_INFO_THROTTLE(5.0, "[Attitude+Altitude MPC] Current Limits: Thrust=%.2f N, Torque=[%.2f, %.2f, %.2f] Nm, Angle=[%.2f, %.2f] rad",
                          param.max_thrust, param.max_torque_x, param.max_torque_y, param.max_torque_z,
                          param.max_phi, param.max_theta);
        ROS_INFO_THROTTLE(1.0, "[Attitude+Altitude MPC] roll = %f, pitch = %f, yaw = %f", acados_out.u0[0], acados_out.u0[1], acados_out.u0[2]);
    }

    return actuator_cmd;
}

// ==================== 중간 스텝 가중치 설정 ====================
bool ATTITUDE_ALTITUDE_MPC::set_intermediate_weights(
    const std::vector<double> &diag_weight_x,
    const std::vector<double> &diag_weight_u)
{
    if (diag_weight_x.size() != ATTITUDE_ALTITUDE_OCP_NX ||
        diag_weight_u.size() != ATTITUDE_ALTITUDE_OCP_NU)
    {
        ROS_ERROR("[Attitude+Altitude MPC] Invalid weight vector size. Expected x:%d, u:%d",
                  ATTITUDE_ALTITUDE_OCP_NX, ATTITUDE_ALTITUDE_OCP_NU);
        return false;
    }

    const int ny = ATTITUDE_ALTITUDE_OCP_NX + ATTITUDE_ALTITUDE_OCP_NU;
    double w[ny * ny] = {0};

    // Q 블록 (상태 가중치)
    for (int j = 0; j < ATTITUDE_ALTITUDE_OCP_NX; j++)
    {
        w[j + ny * j] = diag_weight_x[j];
    }

    // R 블록 (제어 입력 가중치)
    for (int j = 0; j < ATTITUDE_ALTITUDE_OCP_NU; j++)
    {
        w[(ATTITUDE_ALTITUDE_OCP_NX + j) + ny * (ATTITUDE_ALTITUDE_OCP_NX + j)] = diag_weight_u[j];
    }

    // 모든 중간 스텝에 적용
    for (int i = 0; i < ATTITUDE_ALTITUDE_OCP_N; i++)
    {
        ocp_nlp_cost_model_set(attitude_altitude_mpc_capsule->nlp_config, attitude_altitude_mpc_capsule->nlp_dims,
                               attitude_altitude_mpc_capsule->nlp_in, i, "W", w);
    }
    return true;
}

// ==================== 종단 스텝 가중치 설정 ====================
bool ATTITUDE_ALTITUDE_MPC::set_terminal_weights(const std::vector<double> &diag_weight_xn)
{
    if (diag_weight_xn.size() != ATTITUDE_ALTITUDE_OCP_NX)
    {
        ROS_ERROR("[Attitude+Altitude MPC] Invalid terminal weight size. Expected: %d",
                  ATTITUDE_ALTITUDE_OCP_NX);
        return false;
    }

    double w_n[ATTITUDE_ALTITUDE_OCP_NX * ATTITUDE_ALTITUDE_OCP_NX] = {0};

    for (int j = 0; j < ATTITUDE_ALTITUDE_OCP_NX; j++)
    {
        w_n[j + ATTITUDE_ALTITUDE_OCP_NX * j] = diag_weight_xn[j];
    }

    ocp_nlp_cost_model_set(attitude_altitude_mpc_capsule->nlp_config, attitude_altitude_mpc_capsule->nlp_dims,
                           attitude_altitude_mpc_capsule->nlp_in, ATTITUDE_ALTITUDE_OCP_N, "W", w_n);
    return true;
}

// ==================== 쿼터니언 → 오일러 변환 ====================
Eigen::Vector3d ATTITUDE_ALTITUDE_MPC::q2rpy(const geometry_msgs::Quaternion &quaternion)
{
    tf::Quaternion tf_quaternion;
    Eigen::Vector3d euler;
    tf::quaternionMsgToTF(quaternion, tf_quaternion);
    tf::Matrix3x3(tf_quaternion).getRPY(euler.x(), euler.y(), euler.z());
    return euler;
}

// ==================== 오일러 → 쿼터니언 변환 ====================
geometry_msgs::Quaternion ATTITUDE_ALTITUDE_MPC::rpy2q(const Eigen::Vector3d &euler)
{
    tf::Quaternion tf_quaternion;
    tf_quaternion.setRPY(euler.x(), euler.y(), euler.z());
    geometry_msgs::Quaternion quaternion;
    tf::quaternionTFToMsg(tf_quaternion, quaternion);
    return quaternion;
}

float ATTITUDE_ALTITUDE_MPC::inverse_thrust_model(const double &thrust, const float &voltage)
{
    float thrust_normalized;

    if (param.enable_thrust_model)
    {
        thrust_normalized = ((sqrt((thrust_model.mass * thrust) / (thrust_model.K1 * pow(voltage, thrust_model.K2)) +
                                   pow(((1 - thrust_model.K3) / (2 * sqrt(thrust_model.K3))), 2)) -
                              ((1 - thrust_model.K3) / (2 * sqrt(thrust_model.K3)))) /
                             sqrt(thrust_model.K3));
    }
    else
    {
        thrust_normalized = (thrust / (param.mass * g)) * param.hover_thrust;
        ROS_INFO_THROTTLE(1.0, "thrust = %f ", thrust);
        ROS_INFO_THROTTLE(1.0, "thrust_normalized = %f ", thrust_normalized);
    }

    // 클리핑
    if (thrust_normalized > 1.0)
    {
        ROS_ERROR_THROTTLE(1.0, "[Attitude+Altitude MPC] thrust_normalized saturated: %.2f", thrust_normalized);
        thrust_normalized = 1.0;
    }
    else if (thrust_normalized < 0.0)
    {
        ROS_ERROR_THROTTLE(1.0, "[Attitude+Altitude MPC] thrust_normalized negative: %.2f", thrust_normalized);
        thrust_normalized = 0.0;
    }

    return thrust_normalized;
}

// ==================== 디버그 메시지 발행 ====================
void ATTITUDE_ALTITUDE_MPC::pub_debug()
{
    std_msgs::Float64MultiArray debug_msg;
    debug_msg.layout.dim.push_back(std_msgs::MultiArrayDimension());
    debug_msg.layout.dim[0].size = 7;
    debug_msg.layout.dim[0].stride = 1;
    debug_msg.data.clear();

    // [status, kkt_res, cpu_time, thrust, tau_x, tau_y, tau_z]
    debug_msg.data.push_back(acados_out.status);
    debug_msg.data.push_back(acados_out.kkt_res);
    debug_msg.data.push_back(acados_out.cpu_time);
    debug_msg.data.push_back(acados_out.u0[ControlInputs::thrust]);
    debug_msg.data.push_back(acados_out.u0[ControlInputs::torque_x]);
    debug_msg.data.push_back(acados_out.u0[ControlInputs::torque_y]);
    debug_msg.data.push_back(acados_out.u0[ControlInputs::torque_z]);

    debug_pub.publish(debug_msg);
}

// ==================== 콘솔 디버그 출력 ====================
void ATTITUDE_ALTITUDE_MPC::print_debug()
{
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "============= ATTITUDE+ALTITUDE MPC DEBUG =============" << std::endl;

    // 자세 목표 vs 현재
    std::cout << "φ_ref:  " << acados_in.yref[0][SystemStates::phi]
              << "\tφ_gt:   " << acados_in.x0[SystemStates::phi] << std::endl;
    std::cout << "θ_ref:  " << acados_in.yref[0][SystemStates::theta]
              << "\tθ_gt:   " << acados_in.x0[SystemStates::theta] << std::endl;
    std::cout << "ψ_ref:  " << acados_in.yref[0][SystemStates::psi]
              << "\tψ_gt:   " << acados_in.x0[SystemStates::psi] << std::endl;

    // 각속도 목표 vs 현재
    std::cout << "p_ref:  " << acados_in.yref[0][SystemStates::p]
              << "\tp_gt:   " << acados_in.x0[SystemStates::p] << std::endl;
    std::cout << "q_ref:  " << acados_in.yref[0][SystemStates::q]
              << "\tq_gt:   " << acados_in.x0[SystemStates::q] << std::endl;
    std::cout << "r_ref:  " << acados_in.yref[0][SystemStates::r]
              << "\tr_gt:   " << acados_in.x0[SystemStates::r] << std::endl;

    // 고도 목표 vs 현재
    std::cout << "z_ref:  " << acados_in.yref[0][SystemStates::z]
              << "\tz_gt:   " << acados_in.x0[SystemStates::z] << std::endl;
    std::cout << "vz_ref: " << acados_in.yref[0][SystemStates::vz]
              << "\tvz_gt:  " << acados_in.x0[SystemStates::vz] << std::endl;

    // 제어 출력
    std::cout << "T_cmd:  " << acados_out.u0[ControlInputs::thrust]
              << "\t(norm: " << acados_out.u0[ControlInputs::thrust] / param.max_thrust << ")" << std::endl;
    std::cout << "τx_cmd: " << acados_out.u0[ControlInputs::torque_x]
              << "\tτy_cmd: " << acados_out.u0[ControlInputs::torque_y]
              << "\tτz_cmd: " << acados_out.u0[ControlInputs::torque_z] << std::endl;

    // 솔버 상태
    std::cout << "status: " << acados_out.status
              << "\tkkt: " << acados_out.kkt_res
              << "\ttime: " << acados_out.cpu_time * 1000.0 << " ms" << std::endl;
    std::cout << "=======================================================" << std::endl;
}
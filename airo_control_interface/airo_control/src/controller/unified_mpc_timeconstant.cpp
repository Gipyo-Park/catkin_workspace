#include "airo_control/controller/unified_mpc.h"

// ==================== 생성자 ====================
UNIFIED_MPC::UNIFIED_MPC(ros::NodeHandle &nh)
{
    // ========== YAML 파라미터 로드 ==========
    nh.getParam("airo_control_node/unified_mpc/pub_debug", param.pub_debug);
    nh.getParam("airo_control_node/unified_mpc/enable_preview", param.enable_preview);
    nh.getParam("airo_control_node/unified_mpc/enable_thrust_model", param.enable_thrust_model);
    nh.getParam("airo_control_node/unified_mpc/mass", param.mass);
    nh.getParam("airo_control_node/unified_mpc/hover_thrust", param.hover_thrust);
    nh.getParam("airo_control_node/unified_mpc/max_thrust", param.max_thrust);
    nh.getParam("airo_control_node/unified_mpc/max_torque_x", param.max_torque_x);
    nh.getParam("airo_control_node/unified_mpc/max_torque_y", param.max_torque_y);
    nh.getParam("airo_control_node/unified_mpc/max_torque_z", param.max_torque_z);
    nh.getParam("airo_control_node/unified_mpc/max_phi", param.max_phi);
    nh.getParam("airo_control_node/unified_mpc/max_theta", param.max_theta);
    nh.getParam("airo_control_node/unified_mpc/diag_cost_x", param.diag_cost_x);
    nh.getParam("airo_control_node/unified_mpc/diag_cost_u", param.diag_cost_u);
    nh.getParam("airo_control_node/unified_mpc/diag_cost_xn", param.diag_cost_xn);

    // 추력 모델 파라미터 (사용 시)
    if (param.enable_thrust_model)
    {
        nh.getParam("airo_control_node/thrust_model/mass", thrust_model.mass);
        nh.getParam("airo_control_node/thrust_model/K1", thrust_model.K1);
        nh.getParam("airo_control_node/thrust_model/K2", thrust_model.K2);
        nh.getParam("airo_control_node/thrust_model/K3", thrust_model.K3);
    }

    // ========== ROS Publisher 설정 ==========
    debug_pub = nh.advertise<std_msgs::Float64MultiArray>("/airo_control/unified_mpc/debug", 1);

    // ========== Acados 솔버 초기화 ==========
    int create_status = 1;
    create_status = unified_ocp_acados_create(unified_mpc_capsule);
    if (create_status != 0)
    {
        ROS_ERROR_STREAM("[Unified MPC] acados_create() returned status " << create_status << ". Exiting.");
        exit(1);
    }
    ROS_INFO("[Unified MPC] Solver initialized successfully (16-state model with actuator dynamics)");
    ROS_INFO("[Unified MPC] States: %d, Controls: %d, Horizon: %d",
             UNIFIED_OCP_NX, UNIFIED_OCP_NU, UNIFIED_OCP_N);
    ROS_INFO("[Unified MPC] Limits: Thrust=%.2f N, Torque=[%.2f, %.2f, %.2f] Nm, Angle=[%.2f, %.2f] rad",
             param.max_thrust, param.max_torque_x, param.max_torque_y, param.max_torque_z,
             param.max_phi, param.max_theta);

    // ========== 초기값 설정 ==========
    for (unsigned int i = 0; i < UNIFIED_OCP_NU; i++)
        acados_out.u0[i] = 0.0;
    for (unsigned int i = 0; i < UNIFIED_OCP_NX; i++)
        acados_in.x0[i] = 0.0;

    // [NEW] 이전 명령값 초기화 (호버링 상태)
    prev_thrust_cmd = param.mass * g; // 호버링 추력
    prev_torque_x_cmd = 0.0;
    prev_torque_y_cmd = 0.0;
    prev_torque_z_cmd = 0.0;
    first_solve = true;

    // ========== 비용 함수 가중치 설정 ==========
    set_intermediate_weights(param.diag_cost_x, param.diag_cost_u);
    set_terminal_weights(param.diag_cost_xn);
}

// ==================== 소멸자 ====================
UNIFIED_MPC::~UNIFIED_MPC()
{
    unified_ocp_acados_free(unified_mpc_capsule);
}

// ==================== 메인 솔버 (단일 목표) ====================
mavros_msgs::ActuatorControl UNIFIED_MPC::solve(
    const geometry_msgs::PoseStamped &pose,
    const geometry_msgs::TwistStamped &twist,
    const geometry_msgs::AccelStamped &accel,
    const airo_message::ReferenceStamped &ref,
    const sensor_msgs::BatteryState &battery_state)
{
    // 단일 목표를 N+1개로 복사하여 궤적 시퀀스 생성
    airo_message::ReferencePreview ref_preview;
    ref_preview.header = ref.header;
    ref_preview.ref_preview.resize(UNIFIED_OCP_N + 1);
    for (int i = 0; i < UNIFIED_OCP_N + 1; i++)
    {
        ref_preview.ref_preview[i].pose = ref.ref.pose;
        ref_preview.ref_preview[i].twist = ref.ref.twist;
        ref_preview.ref_preview[i].accel = ref.ref.accel;
    }
    return UNIFIED_MPC::solve(pose, twist, accel, ref_preview, battery_state);
}

// ==================== 메인 솔버 (궤적 시퀀스) ====================
mavros_msgs::ActuatorControl UNIFIED_MPC::solve(
    const geometry_msgs::PoseStamped &pose,
    const geometry_msgs::TwistStamped &twist,
    const geometry_msgs::AccelStamped &accel,
    const airo_message::ReferencePreview &ref_preview,
    const sensor_msgs::BatteryState &battery_state)
{
    // ========== ReferencePreview 내용 출력 ==========
    ROS_INFO_THROTTLE(2.0, "========== ReferencePreview Data ==========");
    ROS_INFO_THROTTLE(2.0, "Preview size: %lu steps", ref_preview.ref_preview.size());

    ROS_INFO_THROTTLE(2.0, "[k=0] Pos: (%.3f, %.3f, %.3f)",
                      ref_preview.ref_preview[0].pose.position.x,
                      ref_preview.ref_preview[0].pose.position.y,
                      ref_preview.ref_preview[0].pose.position.z);

    ROS_INFO_THROTTLE(2.0, "[k=0] Vel: (%.3f, %.3f, %.3f)",
                      ref_preview.ref_preview[0].twist.linear.x,
                      ref_preview.ref_preview[0].twist.linear.y,
                      ref_preview.ref_preview[0].twist.linear.z);

    Eigen::Vector3d euler_0 = q2rpy(ref_preview.ref_preview[0].pose.orientation);
    ROS_INFO_THROTTLE(2.0, "[k=0] Euler: (%.3f, %.3f, %.3f) rad",
                      euler_0.x(), euler_0.y(), euler_0.z());

    int NN = ref_preview.ref_preview.size() - 1;
    ROS_INFO_THROTTLE(2.0, "[k=%d] Pos: (%.3f, %.3f, %.3f)", NN,
                      ref_preview.ref_preview[NN].pose.position.x,
                      ref_preview.ref_preview[NN].pose.position.y,
                      ref_preview.ref_preview[NN].pose.position.z);

    ROS_INFO_THROTTLE(2.0, "==========================================");

    // ========== 1. 목표값(Reference) 설정 ==========
    ref_euler = q2rpy(ref_preview.ref_preview[0].pose.orientation);

    // 중간 스텝 목표 설정 (k=0 ~ N-1)
    // yref: [x, y, z, vx, vy, vz, φ, θ, ψ, p, q, r, T_act, τx_act, τy_act, τz_act, T_cmd, τx_cmd, τy_cmd, τz_cmd]
    for (int i = 0; i < UNIFIED_OCP_N; i++)
    {
        // 상태 목표 - 위치 (3)
        acados_in.yref[i][SystemStates::x] = ref_preview.ref_preview[i].pose.position.x;
        acados_in.yref[i][SystemStates::y] = ref_preview.ref_preview[i].pose.position.y;
        acados_in.yref[i][SystemStates::z] = ref_preview.ref_preview[i].pose.position.z;

        // 상태 목표 - 속도 (3)
        acados_in.yref[i][SystemStates::vx] = ref_preview.ref_preview[i].twist.linear.x;
        acados_in.yref[i][SystemStates::vy] = ref_preview.ref_preview[i].twist.linear.y;
        acados_in.yref[i][SystemStates::vz] = ref_preview.ref_preview[i].twist.linear.z;

        // 상태 목표 - 자세 (3)
        acados_in.yref[i][SystemStates::phi] = 0;
        acados_in.yref[i][SystemStates::theta] = 0;
        acados_in.yref[i][SystemStates::psi] = ref_euler.z();

        // 상태 목표 - 각속도 (3)
        acados_in.yref[i][SystemStates::p] = 0.0;
        acados_in.yref[i][SystemStates::q] = 0.0;
        acados_in.yref[i][SystemStates::r] = 0.0;

        // [NEW] 상태 목표 - 액추에이터 상태 (4)
        acados_in.yref[i][SystemStates::T_act] = g * param.mass; // 호버링 추력
        acados_in.yref[i][SystemStates::tau_x_act] = 0.0;
        acados_in.yref[i][SystemStates::tau_y_act] = 0.0;
        acados_in.yref[i][SystemStates::tau_z_act] = 0.0;

        // 제어 입력 목표 (4)
        acados_in.yref[i][UNIFIED_OCP_NX + ControlInputs::thrust_cmd] = g * param.mass;
        acados_in.yref[i][UNIFIED_OCP_NX + ControlInputs::torque_x_cmd] = 0.0;
        acados_in.yref[i][UNIFIED_OCP_NX + ControlInputs::torque_y_cmd] = 0.0;
        acados_in.yref[i][UNIFIED_OCP_NX + ControlInputs::torque_z_cmd] = 0.0;

        ocp_nlp_cost_model_set(unified_mpc_capsule->nlp_config,
                               unified_mpc_capsule->nlp_dims,
                               unified_mpc_capsule->nlp_in,
                               i, "yref", acados_in.yref[i]);
    }

    // ========== 종단 스텝 목표값 설정 (k=N) ==========
    int N = UNIFIED_OCP_N;
    acados_in.yref_e[SystemStates::x] = ref_preview.ref_preview[N].pose.position.x;
    acados_in.yref_e[SystemStates::y] = ref_preview.ref_preview[N].pose.position.y;
    acados_in.yref_e[SystemStates::z] = ref_preview.ref_preview[N].pose.position.z;
    acados_in.yref_e[SystemStates::vx] = ref_preview.ref_preview[N].twist.linear.x;
    acados_in.yref_e[SystemStates::vy] = ref_preview.ref_preview[N].twist.linear.y;
    acados_in.yref_e[SystemStates::vz] = ref_preview.ref_preview[N].twist.linear.z;
    acados_in.yref_e[SystemStates::phi] = 0;
    acados_in.yref_e[SystemStates::theta] = 0;
    acados_in.yref_e[SystemStates::psi] = ref_euler.z();
    acados_in.yref_e[SystemStates::p] = 0.0;
    acados_in.yref_e[SystemStates::q] = 0.0;
    acados_in.yref_e[SystemStates::r] = 0.0;
    // [NEW] 종단 액추에이터 상태 목표
    acados_in.yref_e[SystemStates::T_act] = g * param.mass;
    acados_in.yref_e[SystemStates::tau_x_act] = 0.0;
    acados_in.yref_e[SystemStates::tau_y_act] = 0.0;
    acados_in.yref_e[SystemStates::tau_z_act] = 0.0;

    ocp_nlp_cost_model_set(unified_mpc_capsule->nlp_config,
                           unified_mpc_capsule->nlp_dims,
                           unified_mpc_capsule->nlp_in,
                           N, "yref", acados_in.yref_e);

    // ========== 2. 초기 상태(Initial State) 설정 ==========
    current_euler = q2rpy(pose.pose.orientation);

    // 기존 상태 (12개)
    acados_in.x0[SystemStates::x] = pose.pose.position.x;
    acados_in.x0[SystemStates::y] = pose.pose.position.y;
    acados_in.x0[SystemStates::z] = pose.pose.position.z;
    acados_in.x0[SystemStates::vx] = twist.twist.linear.x;
    acados_in.x0[SystemStates::vy] = twist.twist.linear.y;
    acados_in.x0[SystemStates::vz] = twist.twist.linear.z;
    acados_in.x0[SystemStates::phi] = current_euler.x();
    acados_in.x0[SystemStates::theta] = current_euler.y();
    acados_in.x0[SystemStates::psi] = current_euler.z();
    acados_in.x0[SystemStates::p] = twist.twist.angular.x;
    acados_in.x0[SystemStates::q] = twist.twist.angular.y;
    acados_in.x0[SystemStates::r] = twist.twist.angular.z;

    // [NEW] 액추에이터 상태 (4개)
    // 첫 번째 호출 시: 호버링 상태로 초기화
    // 이후: 이전 명령값을 현재 액추에이터 상태로 사용 (1차 지연 시스템의 연속성)
    if (first_solve)
    {
        acados_in.x0[SystemStates::T_act] = param.mass * g;
        acados_in.x0[SystemStates::tau_x_act] = 0.0;
        acados_in.x0[SystemStates::tau_y_act] = 0.0;
        acados_in.x0[SystemStates::tau_z_act] = 0.0;
        first_solve = false;
    }
    else
    {
        // 이전 명령값이 1차 지연을 거쳐 현재 액추에이터 상태가 됨
        // 간단한 근사: 이전 명령값을 그대로 사용 (실제로는 지연된 값)
        acados_in.x0[SystemStates::T_act] = prev_thrust_cmd;
        acados_in.x0[SystemStates::tau_x_act] = prev_torque_x_cmd;
        acados_in.x0[SystemStates::tau_y_act] = prev_torque_y_cmd;
        acados_in.x0[SystemStates::tau_z_act] = prev_torque_z_cmd;
    }

    // 초기 상태 제약: x(0) = x0
    ocp_nlp_constraints_model_set(unified_mpc_capsule->nlp_config,
                                  unified_mpc_capsule->nlp_dims,
                                  unified_mpc_capsule->nlp_in,
                                  0, "lbx", acados_in.x0);
    ocp_nlp_constraints_model_set(unified_mpc_capsule->nlp_config,
                                  unified_mpc_capsule->nlp_dims,
                                  unified_mpc_capsule->nlp_in,
                                  0, "ubx", acados_in.x0);

    // ========== 3. 제어 입력 제약 설정 ==========
    double lbu[UNIFIED_OCP_NU] = {0.0, -param.max_torque_x, -param.max_torque_y, -param.max_torque_z};
    double ubu[UNIFIED_OCP_NU] = {param.max_thrust, param.max_torque_x, param.max_torque_y, param.max_torque_z};

    for (int i = 0; i < UNIFIED_OCP_N; i++)
    {
        ocp_nlp_constraints_model_set(unified_mpc_capsule->nlp_config,
                                      unified_mpc_capsule->nlp_dims,
                                      unified_mpc_capsule->nlp_in,
                                      i, "lbu", lbu);
        ocp_nlp_constraints_model_set(unified_mpc_capsule->nlp_config,
                                      unified_mpc_capsule->nlp_dims,
                                      unified_mpc_capsule->nlp_in,
                                      i, "ubu", ubu);
    }

    // ========== 4. OCP 풀이 ==========
    acados_status = unified_ocp_acados_solve(unified_mpc_capsule);

    if (acados_status != 0)
    {
        ROS_WARN_STREAM_THROTTLE(1.0, "[Unified MPC] Solver status " << acados_status);
    }
    else
    {
        double tmp_cpu_time = 0.0;
        ocp_nlp_get(unified_mpc_capsule->nlp_config, unified_mpc_capsule->nlp_solver, "time_tot", &tmp_cpu_time);
        ROS_INFO_THROTTLE(1.0, "[Unified MPC] Solved successfully, KKT=%.2e, Time=%.3fms",
                          (double)unified_mpc_capsule->nlp_out->inf_norm_res,
                          tmp_cpu_time * 1000.0);
    }

    // 솔버 상태 정보 저장
    acados_out.status = acados_status;
    acados_out.kkt_res = (double)unified_mpc_capsule->nlp_out->inf_norm_res;
    ocp_nlp_get(unified_mpc_capsule->nlp_config, unified_mpc_capsule->nlp_solver, "time_tot", &acados_out.cpu_time);

    // ========== 5. 최적 제어 입력 추출 ==========
    ocp_nlp_out_get(unified_mpc_capsule->nlp_config,
                    unified_mpc_capsule->nlp_dims,
                    unified_mpc_capsule->nlp_out,
                    0, "u", (void *)acados_out.u0);

    // [NEW] 이전 명령값 저장 (다음 solve에서 액추에이터 상태 초기화에 사용)
    prev_thrust_cmd = acados_out.u0[ControlInputs::thrust_cmd];
    prev_torque_x_cmd = acados_out.u0[ControlInputs::torque_x_cmd];
    prev_torque_y_cmd = acados_out.u0[ControlInputs::torque_y_cmd];
    prev_torque_z_cmd = acados_out.u0[ControlInputs::torque_z_cmd];

    // ========== 6. ActuatorControl 메시지 생성 ==========
    mavros_msgs::ActuatorControl actuator_cmd;

    // 토크 명령 (NEU → NED 변환)
    actuator_cmd.controls[0] = acados_out.u0[ControlInputs::torque_x_cmd];      // τx (그대로)
    actuator_cmd.controls[1] = -1 * acados_out.u0[ControlInputs::torque_y_cmd]; // τy (반전)
    actuator_cmd.controls[2] = -1 * acados_out.u0[ControlInputs::torque_z_cmd]; // τz (반전)

    // 추력 명령 (정규화)
    float thrust_normalized = inverse_thrust_model(acados_out.u0[ControlInputs::thrust_cmd], battery_state.voltage);
    actuator_cmd.controls[3] = -1 * thrust_normalized; // PX4는 음수 추력 사용

    // ========== 7. 디버그 출력 ==========
    if (param.pub_debug)
    {
        pub_debug();
        ROS_INFO_THROTTLE(5.0, "[Unified MPC] Current Limits: Thrust=%.2f N, Torque=[%.2f, %.2f, %.2f] Nm, Angle=[%.2f, %.2f] rad",
                          param.max_thrust, param.max_torque_x, param.max_torque_y, param.max_torque_z,
                          param.max_phi, param.max_theta);
    }

    return actuator_cmd;
}

// ==================== 유틸리티 함수들 (변경 없음) ====================

double UNIFIED_MPC::get_hover_thrust()
{
    return param.hover_thrust;
}

bool UNIFIED_MPC::set_intermediate_weights(const std::vector<double> &diag_weight_x,
                                           const std::vector<double> &diag_weight_u)
{
    if (diag_weight_x.size() != UNIFIED_OCP_NX || diag_weight_u.size() != UNIFIED_OCP_NU)
    {
        ROS_ERROR("[Unified MPC] Invalid weight vector size. Expected x:%d, u:%d, Got x:%lu, u:%lu",
                  UNIFIED_OCP_NX, UNIFIED_OCP_NU, diag_weight_x.size(), diag_weight_u.size());
        return false;
    }

    double w[(UNIFIED_OCP_NX + UNIFIED_OCP_NU) * (UNIFIED_OCP_NX + UNIFIED_OCP_NU)] = {0};

    for (int j = 0; j < UNIFIED_OCP_NX; j++)
    {
        w[j + (UNIFIED_OCP_NX + UNIFIED_OCP_NU) * j] = diag_weight_x[j];
    }

    for (int j = 0; j < UNIFIED_OCP_NU; j++)
    {
        w[UNIFIED_OCP_NX + j + (UNIFIED_OCP_NX + UNIFIED_OCP_NU) * (UNIFIED_OCP_NX + j)] = diag_weight_u[j];
    }

    for (int i = 0; i < UNIFIED_OCP_N; i++)
    {
        ocp_nlp_cost_model_set(unified_mpc_capsule->nlp_config,
                               unified_mpc_capsule->nlp_dims,
                               unified_mpc_capsule->nlp_in,
                               i, "W", w);
    }
    return true;
}

bool UNIFIED_MPC::set_terminal_weights(const std::vector<double> &diag_weight_xn)
{
    if (diag_weight_xn.size() != UNIFIED_OCP_NX)
    {
        ROS_ERROR("[Unified MPC] Invalid terminal weight vector size. Expected %d, Got %lu",
                  UNIFIED_OCP_NX, diag_weight_xn.size());
        return false;
    }

    double w_n[UNIFIED_OCP_NX * UNIFIED_OCP_NX] = {0};

    for (int j = 0; j < UNIFIED_OCP_NX; j++)
    {
        w_n[j + UNIFIED_OCP_NX * j] = diag_weight_xn[j];
    }

    ocp_nlp_cost_model_set(unified_mpc_capsule->nlp_config,
                           unified_mpc_capsule->nlp_dims,
                           unified_mpc_capsule->nlp_in,
                           UNIFIED_OCP_N, "W", w_n);
    return true;
}

Eigen::Vector3d UNIFIED_MPC::q2rpy(const geometry_msgs::Quaternion &quaternion)
{
    tf::Quaternion tf_quaternion;
    Eigen::Vector3d euler;
    tf::quaternionMsgToTF(quaternion, tf_quaternion);
    tf::Matrix3x3(tf_quaternion).getRPY(euler.x(), euler.y(), euler.z());
    return euler;
}

geometry_msgs::Quaternion UNIFIED_MPC::rpy2q(const Eigen::Vector3d &euler)
{
    return tf::createQuaternionMsgFromRollPitchYaw(euler.x(), euler.y(), euler.z());
}

float UNIFIED_MPC::inverse_thrust_model(const double &thrust, const float &voltage)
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

    if (thrust_normalized > 1.0)
    {
        ROS_ERROR_THROTTLE(1.0, "[Unified MPC] thrust_normalized saturated: %.2f", thrust_normalized);
        thrust_normalized = 1.0;
    }
    else if (thrust_normalized < 0.0)
    {
        ROS_ERROR_THROTTLE(1.0, "[Unified MPC] thrust_normalized negative: %.2f", thrust_normalized);
        thrust_normalized = 0.0;
    }

    return thrust_normalized;
}

void UNIFIED_MPC::pub_debug()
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

void UNIFIED_MPC::print_debug()
{
    std::cout << std::fixed << std::setprecision(5);
    std::cout << "----------------------- UNIFIED MPC DEBUG -----------------------" << std::endl;
    std::cout << "x_ref:   " << acados_in.yref[0][SystemStates::x] << "\tx_gt:   " << acados_in.x0[SystemStates::x] << std::endl;
    std::cout << "y_ref:   " << acados_in.yref[0][SystemStates::y] << "\ty_gt:   " << acados_in.x0[SystemStates::y] << std::endl;
    std::cout << "z_ref:   " << acados_in.yref[0][SystemStates::z] << "\tz_gt:   " << acados_in.x0[SystemStates::z] << std::endl;
    std::cout << "phi_ref:   " << acados_in.yref[0][SystemStates::phi] << "\tphi_gt:   " << acados_in.x0[SystemStates::phi] << std::endl;
    std::cout << "theta_ref: " << acados_in.yref[0][SystemStates::theta] << "\ttheta_gt: " << acados_in.x0[SystemStates::theta] << std::endl;
    std::cout << "psi_ref:   " << acados_in.yref[0][SystemStates::psi] << "\tpsi_gt:   " << acados_in.x0[SystemStates::psi] << std::endl;
    std::cout << "T_act:   " << acados_in.x0[SystemStates::T_act] << std::endl;
    std::cout << "thrust_cmd: " << acados_out.u0[ControlInputs::thrust_cmd] << "\ttau_x_cmd: " << acados_out.u0[ControlInputs::torque_x_cmd] << std::endl;
    std::cout << "tau_y_cmd: " << acados_out.u0[ControlInputs::torque_y_cmd] << "\ttau_z_cmd: " << acados_out.u0[ControlInputs::torque_z_cmd] << std::endl;
    std::cout << "solve_time: " << acados_out.cpu_time * 1000.0 << " ms\tstatus: " << acados_out.status << std::endl;
    std::cout << "------------------------------------------------------------------" << std::endl;
}
#include "airo_control/controller/attitude_mpc.h"

// 생성자: 클래스가 생성될 때 호출됩니다.
ATTITUDE_MPC::ATTITUDE_MPC(ros::NodeHandle &nh)
{
    // YAML 파일에서 Attitude MPC 전용 파라미터를 로드합니다.
    // 파라미터 서버의 네임스페이스를 "attitude_mpc"로 구분하는 것이 좋습니다.
    nh.getParam("airo_control_node/attitude_mpc/pub_debug", param.pub_debug);
    nh.getParam("airo_control_node/attitude_mpc/max_torque_x", param.max_torque_x);
    nh.getParam("airo_control_node/attitude_mpc/max_torque_y", param.max_torque_y);
    nh.getParam("airo_control_node/attitude_mpc/max_torque_z", param.max_torque_z);
    nh.getParam("airo_control_node/attitude_mpc/diag_cost_x", param.diag_cost_x);
    nh.getParam("airo_control_node/attitude_mpc/diag_cost_u", param.diag_cost_u);
    nh.getParam("airo_control_node/attitude_mpc/diag_cost_xn", param.diag_cost_xn);

    // 디버그 메시지를 발행할 퍼블리셔를 설정합니다.
    debug_attitude_pub = nh.advertise<std_msgs::Float64MultiArray>("/airo_control/attitude_mpc/debug", 1);

    // Acados 솔버 캡슐을 생성하고 초기화합니다.
    int create_status = 1;
    create_status = attitude_ocp_acados_create(attitude_mpc_capsule);
    if (create_status != 0)
    {
        ROS_ERROR_STREAM("Attitude MPC acados_create() returned status " << create_status << ". Exiting." << std::endl);
        exit(1);
    }
    ROS_INFO("[Attitude MPC] Torque limits: τx=±%.2f, τy=±%.2f, τz=±%.2f", param.max_torque_x, param.max_torque_y, param.max_torque_z);

    // Acados 입출력 변수 초기화
    for (unsigned int i = 0; i < ATTITUDE_OCP_NU; i++)
        acados_out.u0[i] = 0.0;
    for (unsigned int i = 0; i < ATTITUDE_OCP_NX; i++)
        acados_in.x0[i] = 0.0;

    // ========== 비용 함수 가중치 설정 ==========
    // YAML 파일에서 로드한 값으로 가중치를 설정합니다.
    set_intermediate_weights(param.diag_cost_x, param.diag_cost_u);
    set_terminal_weights(param.diag_cost_xn);
}

// 소멸자: 클래스가 소멸될 때 호출됩니다.
ATTITUDE_MPC::~ATTITUDE_MPC()
{
    // 할당된 메모리를 반드시 해제하여 메모리 누수를 방지합니다.
    attitude_ocp_acados_free(attitude_mpc_capsule);
}

// [핵심] 자세 제어 메인 솔버 함수
/**
 * @brief [핵심] 자세 MPC 솔버 함수, 이 솔버는 데이터를 NEU를 주면 NEU 모델이 되고, NED 데이터를 주면 NED 모델이 된다.
 * NEU 쿼터니언과 NED 쿼터니언 값은 다르다.
 * 입력을 변환하지 않고 일관되게 NEU로 처리한 뒤, 출력(토크)만 NED에 맞게 반전(-1) 시켰으므로 정상 작동
 *
 * @param pose 현재 드론 자세 (NEU 쿼터니언)
 * @param twist 현재 각속도 (body frame)
 * @param attitude_ref 위치 MPC가 계산한 목표 자세(NEU 쿼터니언), sequence로 온게 아닌다. 단일 값으로 받는다
 * @return mavros_msgs::ActuatorControl 최적 토크 명령 [τx, τy, τz, thrust]
 *
 * 알고리즘:
 * 1. 목표 자세를 오일러 각으로 변환
 * 2. N+1개 시간 스텝의 목표값(yref) 설정
 * 3. 현재 상태(x0) 설정
 * 4. Acados 비선형 MPC 풀이
 * 5. 최적 제어 입력(u0) 추출
 */
mavros_msgs::ActuatorControl ATTITUDE_MPC::solve(const geometry_msgs::PoseStamped &pose, const geometry_msgs::TwistStamped &twist, const mavros_msgs::AttitudeTarget &attitude_ref)
{
    // 1. 목표값(Reference) 설정
    // NEU 쿼터니언 → NEU 오일러각 (Roll, Pitch, Yaw)
    Eigen::Vector3d ref_euler = q2rpy(attitude_ref.orientation);

    // ========== 중간 스텝 목표값 설정 (k=0~N-1) ==========
    // 비용 함수: J = Σ ||[phi,theta,psi,p,q,r,τx,τy,τz] - yref||²_W
    // 중간 스텝(0 ~ N-1)의 목표값 yref 설정 (9차원)
    for (int i = 0; i < ATTITUDE_OCP_N; i++)
    {
        // 상태 목표 (6차원)
        acados_in.yref[i][SystemStates::phi] = ref_euler.x();   // 목표 Roll
        acados_in.yref[i][SystemStates::theta] = ref_euler.y(); // 목표 Pitch
        acados_in.yref[i][SystemStates::psi] = ref_euler.z(); // 목표 Yaw
        acados_in.yref[i][SystemStates::p] = 0.0; // 목표 roll rate = 0
        acados_in.yref[i][SystemStates::q] = 0.0; // 목표 pitch rate = 0
        acados_in.yref[i][SystemStates::r] = 0.0; // 목표 yaw rate = 0

        // 제어 입력 목표 (3차원)
        acados_in.yref[i][ATTITUDE_OCP_NX + ControlInputs::torque_x] = 0.0; // 목표 τx = 0
        acados_in.yref[i][ATTITUDE_OCP_NX + ControlInputs::torque_y] = 0.0; // 목표 τy = 0
        acados_in.yref[i][ATTITUDE_OCP_NX + ControlInputs::torque_z] = 0.0; // 목표 τz = 0

        // Acados에 목표값 전달
        // 마지막 스텝(종단)을 제외하고 중간 스텝의 yref를 설정
        ocp_nlp_cost_model_set(attitude_mpc_capsule->nlp_config, attitude_mpc_capsule->nlp_dims, attitude_mpc_capsule->nlp_in, i, "yref", acados_in.yref[i]);
    }

    // ========== 종단 스텝 목표값 설정 (k=N) ==========
    // 종단 비용 함수: ||[phi,theta,psi,p,q,r] - yref_e||²_P
    // 종단 스텝(N)의 목표값 yref_e 설정 (6차원)
    double yref_e[ATTITUDE_OCP_NYN] = {0}; // NYN = 6 (상태만, 제어 입력 제외)
    yref_e[SystemStates::phi] = ref_euler.x();
    yref_e[SystemStates::theta] = ref_euler.y();
    yref_e[SystemStates::psi] = ref_euler.z();
    yref_e[SystemStates::p] = 0.0;
    yref_e[SystemStates::q] = 0.0;
    yref_e[SystemStates::r] = 0.0;
    ocp_nlp_cost_model_set(attitude_mpc_capsule->nlp_config, attitude_mpc_capsule->nlp_dims, attitude_mpc_capsule->nlp_in, ATTITUDE_OCP_N, "yref", yref_e);

    // ========== 초기 상태 설정 ==========
    // 2. 초기 상태(Initial State) 설정
    // NEU 쿼터니언 자세 → NEU 오일러각 (Roll, Pitch, Yaw)
    Eigen::Vector3d current_euler = q2rpy(pose.pose.orientation);
    acados_in.x0[SystemStates::phi] = current_euler.x(); // current Roll (body frame)
    acados_in.x0[SystemStates::theta] = current_euler.y(); // current Pitch
    acados_in.x0[SystemStates::psi] = current_euler.z(); // current Yaw
    acados_in.x0[SystemStates::p] = twist.twist.angular.x; // current roll rate (body frame)
    acados_in.x0[SystemStates::q] = twist.twist.angular.y; // current pitch rate
    acados_in.x0[SystemStates::r] = twist.twist.angular.z; // current yaw rate

    // 초기 상태 제약: x(0) = x0 (equality constraint)
    ocp_nlp_constraints_model_set(attitude_mpc_capsule->nlp_config, attitude_mpc_capsule->nlp_dims, attitude_mpc_capsule->nlp_in, 0, "lbx", acados_in.x0);
    ocp_nlp_constraints_model_set(attitude_mpc_capsule->nlp_config, attitude_mpc_capsule->nlp_dims, attitude_mpc_capsule->nlp_in, 0, "ubx", acados_in.x0);

    // 제어 입력 제약 설정 (토크 한계)
    
    // 실행 중에 제약조건의 '값'을 변경하는 기능
    double lbu[ATTITUDE_OCP_NU] = {-param.max_torque_x, -param.max_torque_y, -param.max_torque_z};
    double ubu[ATTITUDE_OCP_NU] = {param.max_torque_x, param.max_torque_y, param.max_torque_z};
    for (int i = 0; i < ATTITUDE_OCP_N; i++)
    {
        ocp_nlp_constraints_model_set(attitude_mpc_capsule->nlp_config,
                                      attitude_mpc_capsule->nlp_dims,
                                      attitude_mpc_capsule->nlp_in,
                                      i, "lbu", lbu);
        ocp_nlp_constraints_model_set(attitude_mpc_capsule->nlp_config,
                                      attitude_mpc_capsule->nlp_dims,
                                      attitude_mpc_capsule->nlp_in,
                                      i, "ubu", ubu);
        

    }
    

    // ========== OCP 풀이 ==========
    // OCP(Optimal Control Problem) 풀기
    acados_status = attitude_ocp_acados_solve(attitude_mpc_capsule);

    // 결과 가져오기
    if (acados_status != 0)
    {
        ROS_WARN_STREAM_THROTTLE(1.0, "[Attitude MPC] Solver status " << acados_status << " (non-zero indicates potential issue)");
        print_debug(); // 실패 시 콘솔 출력
    }
    else
    {
        // ✅ 추가: 성공 시에도 주기적으로 출력

            double tmp_cpu_time = 0.0;
            // Acados 표준 함수를 사용하여 시간 정보를 가져옵니다.
            ocp_nlp_get(attitude_mpc_capsule->nlp_config, attitude_mpc_capsule->nlp_solver, "time_tot", &tmp_cpu_time);

            ROS_INFO_THROTTLE(1.0, "[Attitude MPC] Solved successfully, KKT=%.2e, Time=%.3fms",
                              (double)attitude_mpc_capsule->nlp_out->inf_norm_res,
                              tmp_cpu_time * 1000.0);
        
    }

    // 솔버 상태 정보 저장
    acados_out.status = acados_status;
    acados_out.kkt_res = (double)attitude_mpc_capsule->nlp_out->inf_norm_res; // KKT 잔차(residual)의 무한 노름(infinity norm) 값을 가져와 attitude_mpc_capsule.kkt_res에 저장
    ocp_nlp_get(attitude_mpc_capsule->nlp_config, attitude_mpc_capsule->nlp_solver, "time_tot", &acados_out.cpu_time);

    // 최적 제어 입력 추출 (첫 번째 시간 스텝)
    ocp_nlp_out_get(attitude_mpc_capsule->nlp_config, attitude_mpc_capsule->nlp_dims, attitude_mpc_capsule->nlp_out, 0, "u", (void *)acados_out.u0);

    // ========== ActuatorControl 메시지 생성 ==========
    // 5. 최종 토크 명령 생성 및 반환
    // NEU로 계산되었으니깐 출력값도 NEU에 맞게 torque가 생성되었다.
    // 그래서 NEU 토크 명령을 NED 토크 명령으로 바꾸기 위해 -1을 곱했다
    mavros_msgs::ActuatorControl torque_cmd;
    torque_cmd.controls[0] = acados_out.u0[ControlInputs::torque_x] / param.max_torque_x; // roll torque τx
    torque_cmd.controls[1] = -1 * acados_out.u0[ControlInputs::torque_y] / param.max_torque_y; // pitch torque τy
    torque_cmd.controls[2] = -1 * acados_out.u0[ControlInputs::torque_z] / param.max_torque_z; // yaw torque τz
    // 추력(controls[3])은 FSM에서 채워줄 것이므로 여기서는 설정하지 않습니다.

    // ========== 디버그 출력 ==========
    if (param.pub_debug)
    {
        pub_debug();
        ROS_INFO_THROTTLE(5.0, "[Attitude MPC] Current Torque Limits: [%.2f, %.2f, %.2f]", param.max_torque_x, param.max_torque_y, param.max_torque_z);
        ROS_INFO_THROTTLE(1.0, "[Attitude MPC] roll torque = %f, pitch torque = %f, yaw torque = %f", acados_out.u0[0], acados_out.u0[1], acados_out.u0[2]);
    }



    return torque_cmd;
}

// 디버그 메시지 발행 함수
/**
 * @brief 디버그 메시지 ROS 토픽 발행
 * 토픽: /airo_control/attitude_mpc/debug
 * 데이터: [status, kkt_res, cpu_time]
 */
void ATTITUDE_MPC::pub_debug()
{
    std_msgs::Float64MultiArray debug_msg;
    debug_msg.layout.dim.push_back(std_msgs::MultiArrayDimension());
    debug_msg.layout.dim[0].size = 3;
    debug_msg.layout.dim[0].stride = 1;
    debug_msg.data.clear();
    debug_msg.data.push_back(acados_out.status);
    debug_msg.data.push_back(acados_out.kkt_res);
    debug_msg.data.push_back(acados_out.cpu_time);

    // for (size_t i = 0; i < ATTITUDE_OCP_N + 1; i++)
    // {
    //     debug_msg.data.push_back(acados_param[i][3]);
    // }

    debug_attitude_pub.publish(debug_msg);
}

/**
 * @brief 중간 스텝 비용 함수 가중치 설정
 * 비용 함수: J_k = ||x-xref||²_Q + ||u||²_R
 */
bool ATTITUDE_MPC::set_intermediate_weights(const std::vector<double> &diag_weight_x, const std::vector<double> &diag_weight_u)
{
    if (diag_weight_x.size() != ATTITUDE_OCP_NX || diag_weight_u.size() != ATTITUDE_OCP_NU)
    {
        ROS_ERROR("[Attitude MPC] Invalid weight vector size");
        return false;
    }

    // W = diag([Q, R]) 생성 (9x9 대각 행렬)
    double w[(ATTITUDE_OCP_NX + ATTITUDE_OCP_NU) * (ATTITUDE_OCP_NX + ATTITUDE_OCP_NU)] = {0};

    // for (int j = 0; j < (ATTITUDE_OCP_NX + ATTITUDE_OCP_NU) * (ATTITUDE_OCP_NX + ATTITUDE_OCP_NU); j++)
    // {
    //     w[j] = 0.0;
    // }

    // Q 블록 (상태 가중치)
    for (int j = 0; j < ATTITUDE_OCP_NX; j++)
    {
        w[j + (ATTITUDE_OCP_NX + ATTITUDE_OCP_NU) * j] = diag_weight_x[j];
    }

    // R 블록 (제어 입력 가중치)
    for (int j = 0; j < ATTITUDE_OCP_NU; j++)
    {
        w[ATTITUDE_OCP_NX + j + (ATTITUDE_OCP_NX + ATTITUDE_OCP_NU) * (ATTITUDE_OCP_NX + j)] = diag_weight_u[j];
    }

    // 모든 중간 스텝에 적용
    for (int i = 0; i < ATTITUDE_OCP_N; i++)
    {
        ocp_nlp_cost_model_set(attitude_mpc_capsule->nlp_config, attitude_mpc_capsule->nlp_dims, attitude_mpc_capsule->nlp_in, i, "W", w);
    }
    return true;
}

/**
 * @brief 종단 스텝 비용 함수 가중치 설정
 * 비용 함수: J_N = ||xN-xref_N||²_P
 */
bool ATTITUDE_MPC::set_terminal_weights(const std::vector<double> &diag_weight_xn)
{
    if (diag_weight_xn.size() != ATTITUDE_OCP_NX)
    {
        ROS_ERROR("[Attitude MPC] Invalid terminal weight vector size");
        return false;
    }

    // P = diag(weight_xn) 생성 (6x6 대각 행렬)
    double w_n[ATTITUDE_OCP_NX * ATTITUDE_OCP_NX] = {0};

    for (int j = 0; j < ATTITUDE_OCP_NX; j++)
    {
        w_n[j + ATTITUDE_OCP_NX * j] = diag_weight_xn[j];
    }

    ocp_nlp_cost_model_set(attitude_mpc_capsule->nlp_config, attitude_mpc_capsule->nlp_dims, attitude_mpc_capsule->nlp_in, ATTITUDE_OCP_N, "W", w_n);
    return true;
}

/**
 * @brief 쿼터니언 → 오일러각 변환
 * @param quaternion ROS geometry_msgs::Quaternion
 * @return Eigen::Vector3d (roll, pitch, yaw)
 */
// 쿼터니언 -> 오일러 변환 함수
Eigen::Vector3d ATTITUDE_MPC::q2rpy(const geometry_msgs::Quaternion &quaternion)
{
    tf::Quaternion tf_quaternion;
    Eigen::Vector3d euler;
    tf::quaternionMsgToTF(quaternion, tf_quaternion);
    tf::Matrix3x3(tf_quaternion).getRPY(euler.x(), euler.y(), euler.z());
    return euler;
}

/**
 * @brief 콘솔 디버그 출력
 * 목표값 vs 현재값 비교, 제어 출력, 솔버 상태 출력
 */
void ATTITUDE_MPC::print_debug()
{
    // C++ 표준 라이브러리를 사용하여 소수점 출력을 고정하고 정밀도를 설정합니다.
    std::cout << std::fixed << std::setprecision(5);

    // 디버그 정보 출력 시작을 알리는 구분선
    std::cout << "----------------------- ATTITUDE MPC DEBUG -----------------------" << std::endl;

    // 목표 각도(ref)와 현재 각도(gt)를 비교하여 출력
    std::cout << "phi_ref:   " << acados_in.yref[0][SystemStates::phi] << "\tphi_gt:   " << acados_in.x0[SystemStates::phi] << std::endl;
    std::cout << "theta_ref: " << acados_in.yref[0][SystemStates::theta] << "\ttheta_gt: " << acados_in.x0[SystemStates::theta] << std::endl;
    std::cout << "psi_ref:   " << acados_in.yref[0][SystemStates::psi] << "\tpsi_gt:   " << acados_in.x0[SystemStates::psi] << std::endl;

    // 목표 각속도(ref)와 현재 각속도(gt)를 비교하여 출력 (목표 각속도는 보통 0)
    std::cout << "p_ref:     " << acados_in.yref[0][SystemStates::p] << "\tp_gt:     " << acados_in.x0[SystemStates::p] << std::endl;
    std::cout << "q_ref:     " << acados_in.yref[0][SystemStates::q] << "\tq_gt:     " << acados_in.x0[SystemStates::q] << std::endl;
    std::cout << "r_ref:     " << acados_in.yref[0][SystemStates::r] << "\tr_gt:     " << acados_in.x0[SystemStates::r] << std::endl;

    // MPC가 계산한 최종 제어 출력(토크 명령)을 출력
    std::cout << "tau_x_cmd: " << acados_out.u0[ControlInputs::torque_x] << "\ttau_y_cmd:" << acados_out.u0[ControlInputs::torque_y] << "\ttau_z_cmd:" << acados_out.u0[ControlInputs::torque_z] << std::endl;

    // 솔버의 상태 정보(계산 시간, 성공 여부)와 현재 ROS 시간을 출력
    std::cout << "solve_time: " << acados_out.cpu_time * 1000.0 << "\tstatus: " << acados_out.status << "\tros_time: " << ros::Time::now().toSec() << std::endl;

    // 디버그 정보 출력 종료를 알리는 구분선
    std::cout << "------------------------------------------------------------------" << std::endl;
}
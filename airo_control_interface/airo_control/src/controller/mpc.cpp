#include "airo_control/controller/mpc.h"

MPC::MPC(ros::NodeHandle& nh){
    // Get MPC parameters
    nh.getParam("airo_control_node/mpc/pub_debug",param.pub_debug);
    nh.getParam("airo_control_node/mpc/enable_preview",param.enable_preview);
    nh.getParam("airo_control_node/mpc/enable_thrust_model",param.enable_thrust_model);
    nh.getParam("airo_control_node/mpc/hover_thrust",param.hover_thrust);
    nh.getParam("airo_control_node/mpc/tau_phi",param.tau_phi);
    nh.getParam("airo_control_node/mpc/tau_theta",param.tau_theta);
    nh.getParam("airo_control_node/mpc/tau_psi",param.tau_psi);
    nh.getParam("airo_control_node/mpc/diag_cost_x",param.diag_cost_x);
    nh.getParam("airo_control_node/mpc/diag_cost_u",param.diag_cost_u);
    nh.getParam("airo_control_node/mpc/diag_cost_xn",param.diag_cost_xn);
    nh.getParam("airo_control_node/mpc/max_thrust", param.max_thrust);
    nh.getParam("airo_control_node/mpc/max_phi", param.max_phi);
    nh.getParam("airo_control_node/mpc/max_theta", param.max_theta);

    if (param.enable_thrust_model){
        nh.getParam("airo_control_node/thrust_model/mass",thrust_model.mass);
        nh.getParam("airo_control_node/thrust_model/K1",thrust_model.K1);
        nh.getParam("airo_control_node/thrust_model/K2",thrust_model.K2);
        nh.getParam("airo_control_node/thrust_model/K3",thrust_model.K3);
    }

    // Set publishers
    debug_pub = nh.advertise<std_msgs::Float64MultiArray>("/airo_control/mpc/debug",1);

    // Initialize MPC
    int create_status = 1;
    create_status = quadrotor_acados_create(mpc_capsule);
    if (create_status != 0){
        ROS_INFO_STREAM("acados_create() returned status " << create_status << ". Exiting." << std::endl);
        exit(1);
    }
    ROS_INFO("[Position MPC] Torque limits: Thrust=±%.2f, φ=±%.2f, θ=±%.2f", param.max_thrust, param.max_phi, param.max_theta);

    for(unsigned int i=0; i < QUADROTOR_NU; i++) acados_out.u0[i] = 0.0;
    for(unsigned int i=0; i < QUADROTOR_NX; i++) acados_in.x0[i] = 0.0;

    // Set weights
    set_intermediate_weights(param.diag_cost_x,param.diag_cost_u);
    set_terminal_weights(param.diag_cost_xn);
}

mavros_msgs::AttitudeTarget MPC::solve(const geometry_msgs::PoseStamped& current_pose, const geometry_msgs::TwistStamped& current_twist, const geometry_msgs::AccelStamped& current_accel, const airo_message::ReferenceStamped& ref, const sensor_msgs::BatteryState& battery_state){
    // Resize ref to fit prediction horizon
    /*
        이 함수는 복잡한 MPC 계산을 직접 수행하지 않습니다. 
        대신, 입력으로 받은 **단일 목표 지점(ref)**을 예측 구간(QUADROTOR_N+1)의 길이만큼 복사하여 
        **미래에도 계속 같은 지점을 목표로 하는 정적인 예측 궤적(ref_preview)**을 만듭니다
    */
    airo_message::ReferencePreview ref_preview;
    ref_preview.header = ref.header;
    ref_preview.ref_preview.resize(QUADROTOR_N+1);
    for (int i = 0; i < QUADROTOR_N+1; i++){
        ref_preview.ref_preview[i].pose = ref.ref.pose;
        ref_preview.ref_preview[i].twist = ref.ref.twist;
        ref_preview.ref_preview[i].accel = ref.ref.accel;
    }
    return MPC::solve(current_pose,current_twist,current_accel,ref_preview,battery_state);
}

mavros_msgs::AttitudeTarget MPC::solve(const geometry_msgs::PoseStamped& current_pose, const geometry_msgs::TwistStamped& current_twist, const geometry_msgs::AccelStamped& current_accel, const airo_message::ReferencePreview& ref_preview, const sensor_msgs::BatteryState& battery_state){
    // Set reference
    /*
        이게 mpc의 메인 인듯하다

    */
    ref_euler = BASE_CONTROLLER::q2rpy(ref_preview.ref_preview[0].pose.orientation);
    for (int i = 0; i < QUADROTOR_N+1; i++){
        /*
            참조 궤적(yref) 설정
        */
        acados_in.yref[i][0] = ref_preview.ref_preview[i].pose.position.x;  // earth position x
        acados_in.yref[i][1] = ref_preview.ref_preview[i].pose.position.y;  // earth position y
        acados_in.yref[i][2] = ref_preview.ref_preview[i].pose.position.z;  // earth position z
        acados_in.yref[i][3] = ref_preview.ref_preview[i].twist.linear.x;   // earth velocity x
        acados_in.yref[i][4] = ref_preview.ref_preview[i].twist.linear.y;   // earth velocity y
        acados_in.yref[i][5] = ref_preview.ref_preview[i].twist.linear.z;   // earth velocity z
        acados_in.yref[i][6] = 0;   // phi
        acados_in.yref[i][7] = 0;   // theta
        acados_in.yref[i][8] = g;   // earth linear acceleration z = thrust_cmd
        acados_in.yref[i][9] = 0;   // phi_cmd
        acados_in.yref[i][10] = 0;  // theta_cmd
        ocp_nlp_cost_model_set(mpc_capsule->nlp_config, mpc_capsule->nlp_dims, mpc_capsule->nlp_in, i, "yref", acados_in.yref[i]);
    }

    // Set initial states
    /*
        초기 상태(x0) 설정
    */
    current_euler = BASE_CONTROLLER::q2rpy(current_pose.pose.orientation);
    acados_in.x0[x] = current_pose.pose.position.x; // earth position x
    acados_in.x0[y] = current_pose.pose.position.y; // earth position y
    acados_in.x0[z] = current_pose.pose.position.z; // earth position z
    acados_in.x0[u] = current_twist.twist.linear.x; // earth velocity x
    acados_in.x0[v] = current_twist.twist.linear.y; // earth velocity y
    acados_in.x0[w] = current_twist.twist.linear.z; // earth velocity z
    acados_in.x0[phi] = current_euler.x();  // phi
    acados_in.x0[theta] = current_euler.y();    // theta

    // x0(초기 상태)를 업데이트하는 코드
    ocp_nlp_constraints_model_set(mpc_capsule->nlp_config,mpc_capsule->nlp_dims,mpc_capsule->nlp_in, 0, "lbx", acados_in.x0);
    ocp_nlp_constraints_model_set(mpc_capsule->nlp_config,mpc_capsule->nlp_dims,mpc_capsule->nlp_in, 0, "ubx", acados_in.x0);
    // ocp_nlp_constraints_model_set(mpc_capsule->nlp_config, mpc_capsule->nlp_dims, mpc_capsule->nlp_in, mpc_capsule->nlp_out, 0, "lbx", acados_in.x0);
    // ocp_nlp_constraints_model_set(mpc_capsule->nlp_config, mpc_capsule->nlp_dims, mpc_capsule->nlp_in, mpc_capsule->nlp_out, 0, "ubx", acados_in.x0);

    
    // 제어 입력 제약 설정 (토크 한계)

    // 실행 중에 제약조건의 '값'을 변경하는 기능
    double lbu[QUADROTOR_NU] = {0, -param.max_phi, -param.max_theta};
    double ubu[QUADROTOR_NU] = {param.max_thrust, param.max_phi, param.max_theta};
    for (int i = 0; i < QUADROTOR_N; i++)
    {
        ocp_nlp_constraints_model_set(mpc_capsule->nlp_config,
                                      mpc_capsule->nlp_dims,
                                      mpc_capsule->nlp_in,
                                      i, "lbu", lbu);
        ocp_nlp_constraints_model_set(mpc_capsule->nlp_config,
                                      mpc_capsule->nlp_dims,
                                      mpc_capsule->nlp_in,
                                      i, "ubu", ubu);
    }
    

    // Set parameters
    /*
        실시간 파라미터(p) 업데이트
        p = 드론의 롤/피치 자세 제어 응답 속도를 나타내는 시정수(time constant)입니다. mpc_gazebo.yaml 파일값
    */
    for (int i = 0; i < QUADROTOR_N+1; i++){
        acados_param[i][0] = param.tau_phi;
        acados_param[i][1] = param.tau_theta;

        // For yaw prediction
        if (i == 0){
            acados_param[i][2] = current_euler.z();
        }
        else{
            Eigen::Vector3d dummy_euler = BASE_CONTROLLER::q2rpy(ref_preview.ref_preview[i-1].pose.orientation);
            if (dummy_euler.z() - acados_param[i-1][3] > M_PI){
                dummy_euler.z() = dummy_euler.z() - 2*M_PI;
            }
            else if (dummy_euler.z() - acados_param[i-1][3] < -M_PI){
                dummy_euler.z() = dummy_euler.z() + 2*M_PI;
            }
            acados_param[i][2] = acados_param[i-1][2] + 1.0/QUADROTOR_N * (dummy_euler.z() - acados_param[i-1][2]) / param.tau_psi;
        }
        quadrotor_acados_update_params(mpc_capsule,i,acados_param[i],QUADROTOR_NP);
    }
    
    // Solve OCP
    /*
        quadrotor_acados_solve 가 위의 정보를 바탕으로 최적화 계산하고 최적의 제어 입력 시퀀스를 찾아냅니다
        acados_status 는 acados 솔버가 풀었는지 못풀엇는지 가르쳐주는 변수이다 4 이면 못푼거, 0이면 푼거
        현재 코드는 acados_status가 0일 때는 특별히 아무것도 출력하지 않습니다. 이는 "성공했을 때는 조용하고, 문제가 있을 때만 알린다
    */
    acados_status = quadrotor_acados_solve(mpc_capsule);
    if (acados_status != 0){
        ROS_WARN_STREAM_THROTTLE(1.0,"[Position MPC] acados returned status " << acados_status << std::endl);
        // MPC::print_debug();   
    }
    else
    {
        // ✅ 추가: 성공 시에도 주기적으로 출력

        double tmp_cpu_time = 0.0;
        // Acados 표준 함수를 사용하여 시간 정보를 가져옵니다.
        ocp_nlp_get(mpc_capsule->nlp_config, mpc_capsule->nlp_solver, "time_tot", &tmp_cpu_time);

        ROS_INFO_THROTTLE(1.0, "[Position MPC] Solved successfully, KKT=%.2e, Time=%.3fms",
                          (double)mpc_capsule->nlp_out->inf_norm_res,
                          tmp_cpu_time * 1000.0);
    }
    
    acados_out.status = acados_status;
    acados_out.kkt_res = (double)mpc_capsule->nlp_out->inf_norm_res; // KKT 잔차(residual)의 무한 노름(infinity norm) 값을 가져와 acados_out.kkt_res에 저장
    /*
        수학적 의미: 최적화 문제에서 **"현재 찾은 해가 진짜 최적해(정답)에 얼마나 가까운가?"**를 나타내는 오차 값입니다. KKT(Karush-Kuhn-Tucker) 조건은 최적화 문제의 해가 되기 위한 필수 조건들입니다.
        직관적 의미: "수학적으로 완벽한 정답"과 "현재 계산된 답" 사이의 거리입니다.
    */

    ocp_nlp_get(mpc_capsule->nlp_config, mpc_capsule->nlp_solver, "time_tot", &acados_out.cpu_time);
    /*
        ocp_nlp_get 함수를 통해 Acados 솔버가 최적 해를 찾는 데 **소요된 총 계산 시간(CPU time)**을 가져와 acados_out.cpu_time 변수에 저장
        이 값을 통해 MPC 제어기가 실시간 요구사항(예: 100Hz 루프에서는 0.01초 이내)을 만족하는지 확인할 수 있습니다

        Acados 솔버가 한 번의 최적화 문제를 푸는 데 걸린 실제 시간입니다.
        드론의 상태(위치, 속도 등)를 넣고 -> 계산을 돌려서 -> 제어 입력(추력, 각도)을 뱉어내기까지 걸린 순수 연산 시간입니다.
    */

    /*
        이 ocp_nlp_out_get 함수가 바로 mpc_capsule에 저장된 수많은 결과 중에서, 
        **"지금 당장 실행해야 할 첫 번째 제어 입력(stage 0의 "u")"**을 acados_out.u0 변수로 꺼내오는 역할을 합니다.
        ocp_nlp_out_get 함수가 제어입력 시퀀스 중에 첫번째 제어입력(u0) 를 변수(acados_out.u0)로 추출한다
        acados_out.u0[0]: 최적 추력 가속도(a_z)

        acados_out.u0[1]: 최적 목표 롤(phi_cmd)

        acados_out.u0[2]: 최적 목표 피치(theta_cmd)
    */
    ocp_nlp_out_get(mpc_capsule->nlp_config, mpc_capsule->nlp_dims, mpc_capsule->nlp_out, 0, "u", (void *)acados_out.u0);

    /*
        BASE_CONTROLLER::inverse_thrust_model 에서 최적 추력 가속도(acados_out.u0[0])를 이용해서 값을 [0 1] 사이값으로 정규화 시켜서 온다
    */
    attitude_target.thrust = inverse_thrust_model(acados_out.u0[0],battery_state.voltage,param,thrust_model);
    target_euler.x() = acados_out.u0[1];
    target_euler.y() = acados_out.u0[2];
    target_euler.z() = ref_euler.z();

    /*
        mpc 에서 NEU 오일러 값으로 구해진거를 NEU 쿼터니언 자세로 바꿔서 px4 에 mavros 를 통해 전달
    */
    geometry_msgs::Quaternion target_quaternion = BASE_CONTROLLER::rpy2q(target_euler);
    attitude_target.orientation = target_quaternion;

    if (param.pub_debug){
        pub_debug();
        ROS_INFO_THROTTLE(5.0, "[Position MPC] Current Control input Limits: [%.2f, %.2f, %.2f]", param.max_thrust, param.max_phi, param.max_theta);
        ROS_INFO_THROTTLE(1.0, "[Position MPC] roll angle (rad) = %f, pitch angle (rad) = %f, yaw angle (rad) = %f", acados_out.u0[1], acados_out.u0[2], ref_euler.z());
    }

    return attitude_target;
}

double MPC::get_hover_thrust(){
    return param.hover_thrust;
}

bool MPC::set_intermediate_weights(const std::vector<double>&diag_weight_x, const std::vector<double>&diag_weight_u){
    if (diag_weight_x.size() != QUADROTOR_NX || diag_weight_u.size() != QUADROTOR_NU){
        return false;
    }

	double w[(QUADROTOR_NX+QUADROTOR_NU)*(QUADROTOR_NX+QUADROTOR_NU)];
	for (int j = 0; j < (QUADROTOR_NX+QUADROTOR_NU)*(QUADROTOR_NX+QUADROTOR_NU); j++){
		w[j] = 0.0;
    }
	for (int j = 0; j < QUADROTOR_NX; j++){
        w[j + (QUADROTOR_NX+QUADROTOR_NU) * j] = diag_weight_x[j];
    }
	for (int j = 0; j < QUADROTOR_NU; j++){
        w[QUADROTOR_NX+j + (QUADROTOR_NX+QUADROTOR_NU) * (QUADROTOR_NX+j)] = diag_weight_u[j];
    }
		
    for (int i = 0; i < QUADROTOR_N; i++){
        ocp_nlp_cost_model_set(mpc_capsule->nlp_config,mpc_capsule->nlp_dims,mpc_capsule->nlp_in,i,"W",w);
    }
    return true;
}

bool MPC::set_terminal_weights(const std::vector<double>&diag_weight_xn){
    if (diag_weight_xn.size() != QUADROTOR_NX){
        return false;
    }

    double w_n[QUADROTOR_NX*QUADROTOR_NX];
	for (int j = 0; j < QUADROTOR_NX*QUADROTOR_NX; j++){
        w_n[j] = 0.0;
    }
	for (int j = 0; j < QUADROTOR_NX; j++){
        w_n[j + QUADROTOR_NX * j] = diag_weight_xn[j];
    }

    ocp_nlp_cost_model_set(mpc_capsule->nlp_config,mpc_capsule->nlp_dims,mpc_capsule->nlp_in,QUADROTOR_N,"W",w_n);
    return true;
}

void MPC::pub_debug(){
    std_msgs::Float64MultiArray debug_msg;
    debug_msg.layout.dim.push_back(std_msgs::MultiArrayDimension());
    debug_msg.layout.dim[0].size = QUADROTOR_N + 4;
    debug_msg.layout.dim[0].stride = 1;
    debug_msg.data.clear();
    debug_msg.data.push_back(acados_out.status);    // [0] status = 0 (성공)
    debug_msg.data.push_back(acados_out.kkt_res);   // [1] KKT residual
    debug_msg.data.push_back(acados_out.cpu_time);  // [2] CPU time
    
    // 21개의 yaw 각도 예측값
    // for (size_t i = 0; i < QUADROTOR_N + 1; i++){
    //     debug_msg.data.push_back(acados_param[i][3]);
    // }

    debug_pub.publish(debug_msg);
}

void MPC::print_debug(){
    std::cout << "-----------------------------------POSITION MPC DEBUG-------------------------------------------" << std::endl;
    std::cout << "x_ref:      " << acados_in.yref[0][0] << "\ty_ref:      " << acados_in.yref[0][1] << "\tz_ref:         " << acados_in.yref[0][2] << std::endl;
    std::cout << "x_gt:       " << acados_in.x0[x] << "\ty_gt:       " << acados_in.x0[y] << "\tz_gt:          " << acados_in.x0[z] << std::endl;
    std::cout << "theta_cmd:  " << target_euler.y() << "\tphi_cmd:    " << target_euler.x() <<  "\tpsi_cmd:       " << target_euler.z() << std::endl;
    std::cout << "theta_gt:   " << current_euler.y() << "\tphi_gt:     " << current_euler.x() <<  "\tpsi_gt:        " << current_euler.z() << std::endl;
    std::cout << "thrust_cmd: " << attitude_target.thrust << "\tsolve_time: "<< acados_out.cpu_time  << "\tacados_status: " << acados_out.status << std::endl;
    std::cout << "ros_time:   " << std::fixed << ros::Time::now().toSec() << std::endl;
    std::cout << "----------------------------------POSITION MPC DEBUG--------------------------------------------" << std::endl;
}
#include "airo_control/airo_control_fsm.h"

AIRO_CONTROL_FSM::AIRO_CONTROL_FSM(ros::NodeHandle& nh){
    // ROS Parameters
    // fsm_gazebo.yaml  과 mpc_gazebo.yaml 에서 파라미터가 정해진다.
    // airo_control_node 노드의 fsm이라는 ns에서 controller_type 을 CONTROLLER_TYPE 에 담아라
    nh.getParam("airo_control_node/fsm/controller_type",CONTROLLER_TYPE);
    nh.getParam("airo_control_node/fsm/use_attitude_controller", USE_ATTITUDE_CONTROLLER); // <--- 새로운 파라미터 로드
    nh.getParam("airo_control_node/fsm/enable_logging",ENABLE_LOGGING);
    nh.getParam("airo_control_node/fsm/pose_topic", POSE_TOPIC); // /mavros/local_position/pose
    nh.getParam("airo_control_node/fsm/twist_topic", TWIST_TOPIC); // /mavros/local_position/velocity_local
    nh.getParam("airo_control_node/fsm/state_timeout",STATE_TIMEOUT);
    nh.getParam("airo_control_node/fsm/rc_timeout",RC_TIMEOUT);
    nh.getParam("airo_control_node/fsm/odom_timeout",ODOM_TIMEOUT);
    nh.getParam("airo_control_node/fsm/command_timeout",COMMAND_TIMEOUT);
    nh.getParam("airo_control_node/fsm/motor_speedup_time",MOTOR_SPEEDUP_TIME);
    nh.getParam("airo_control_node/fsm/takeoff_height",TAKEOFF_HEIGHT);
    nh.getParam("airo_control_node/fsm/takeoff_land_speed",TAKEOFF_LAND_SPEED);
    nh.getParam("airo_control_node/fsm/reject_takeoff_twist_threshold",REJECT_TAKEOFF_TWIST_THRESHOLD);
    nh.getParam("airo_control_node/fsm/hover_max_velocity",HOVER_MAX_VELOCITY);
    nh.getParam("airo_control_node/fsm/hover_max_yaw_rate",HOVER_MAX_YAW_RATE);
    nh.getParam("airo_control_node/fsm/check_safety_volumn",CHECK_SAFETY_VOLUMN);
    nh.getParam("airo_control_node/fsm/safety_volumn",SAFETY_VOLUMN); // min_x max_x min_y max_y max_z
    nh.getParam("airo_control_node/fsm/without_rc",WITHOUT_RC);

    nh.getParam("airo_control_node/fsm/throttle_channel",rc_param.THROTTLE_CHANNEL);
    nh.getParam("airo_control_node/fsm/yaw_channel",rc_param.YAW_CHANNEL);
    nh.getParam("airo_control_node/fsm/pitch_channel",rc_param.PITCH_CHANNEL);
    nh.getParam("airo_control_node/fsm/roll_channel",rc_param.ROLL_CHANNEL);
    nh.getParam("airo_control_node/fsm/fsm_channel",rc_param.FSM_CHANNEL);
    nh.getParam("airo_control_node/fsm/command_channel",rc_param.COMMAND_CHANNEL);
    nh.getParam("airo_control_node/fsm/reboot_channel",rc_param.REBOOT_CHANNEL);
    nh.getParam("airo_control_node/fsm/kill_channel",rc_param.KILL_CHANNEL);
    nh.getParam("airo_control_node/fsm/reverse_throttle",rc_param.REVERSE_THROTTLE);
    nh.getParam("airo_control_node/fsm/reverse_yaw",rc_param.REVERSE_YAW);
    nh.getParam("airo_control_node/fsm/reverse_pitch",rc_param.REVERSE_PITCH);
    nh.getParam("airo_control_node/fsm/reverse_roll",rc_param.REVERSE_ROLL);
    nh.getParam("airo_control_node/fsm/switch_threshold",rc_param.SWITCH_THRESHOLD);
    nh.getParam("airo_control_node/fsm/joystick_deadzone",rc_param.JOYSTICK_DEADZONE);
    nh.getParam("airo_control_node/fsm/check_centered_threshold",rc_param.CHECK_CENTERED_THRESHOLD);

    // ROS Sub & Pub
    pose_sub = nh.subscribe<geometry_msgs::PoseStamped>(POSE_TOPIC,5,&AIRO_CONTROL_FSM::pose_cb,this);
    twist_sub = nh.subscribe<geometry_msgs::TwistStamped>(TWIST_TOPIC,5,&AIRO_CONTROL_FSM::twist_cb,this);
    imu_sub = nh.subscribe<sensor_msgs::Imu>("/mavros/imu/data",5,&AIRO_CONTROL_FSM::imu_cb,this);
    state_sub = nh.subscribe<mavros_msgs::State>("/mavros/state",1,&AIRO_CONTROL_FSM::state_cb,this);
    extended_state_sub = nh.subscribe<mavros_msgs::ExtendedState>("/mavros/extended_state",1,&AIRO_CONTROL_FSM::extended_state_cb,this);
    rc_input_sub = nh.subscribe<mavros_msgs::RCIn>("/mavros/rc/in",1,&AIRO_CONTROL_FSM::rc_input_cb,this);
    command_sub = nh.subscribe<airo_message::ReferenceStamped>("/airo_control/setpoint",1,&AIRO_CONTROL_FSM::external_command_cb,this);
    command_preview_sub = nh.subscribe<airo_message::ReferencePreview>("/airo_control/setpoint_preview",5,&AIRO_CONTROL_FSM::external_command_preview_cb,this);
    takeoff_land_sub = nh.subscribe<airo_message::TakeoffLandTrigger>("/airo_control/takeoff_land_trigger",1,&AIRO_CONTROL_FSM::takeoff_land_cb,this);
    battery_state_sub = nh.subscribe<sensor_msgs::BatteryState>("/mavros/battery",1,&AIRO_CONTROL_FSM::battery_state_cb,this);
    setpoint_pub = nh.advertise<mavros_msgs::AttitudeTarget>("/mavros/setpoint_raw/attitude", 1); // /mavros/setpoint_raw/attitude 이 토픽으로 전달하면, NEU 쿼터니언 자세를 자동으로 NED 쿼터니언 자세로 변환해줌

    // ActuatorControl은 자세 제어기 또는 통합 제어기 사용 시에만 필요
    if (USE_ATTITUDE_CONTROLLER || CONTROLLER_TYPE == "unified_mpc" || CONTROLLER_TYPE == "cascaded_mpc_v2")
    {
        // 자세 제어기를 사용할 때만 ActuatorControl 퍼블리셔를 초기화합니다.
        actuator_pub = nh.advertise<mavros_msgs::ActuatorControl>("/mavros/actuator_control", 1); // /mavros/actuator_control 이 토픽으로 전달하면, 있는 그대로 전달됨. NED 좌표계로 계산한 입력값을 그대로 전달
    }
    fsm_info_pub = nh.advertise<airo_message::FSMInfo>("/airo_control/fsm_info",1);

    // ROS Services
    setmode_srv = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    arm_srv = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    reboot_srv = nh.serviceClient<mavros_msgs::CommandLong>("/mavros/cmd/command");

    // Initialize FSM & Controller
    // fsm_gazebo.yaml 에서 정한 controller_type 을 여기서 활용
    // enum STATE_FSM 데이터 타입을 사용자 맘대로 만든거다. 그 데이터 타입을 이용한 변수가 state_fsm 이다.
    state_fsm = RC_MANUAL;
    if (ENABLE_LOGGING){
        init_log();
    }

    if (CONTROLLER_TYPE == "unified_mpc")
    {
        // 통합 제어기 모드: 위치+자세를 하나의 MPC로 처리
        ROS_INFO("[AIRo Control] Unified Controller Mode Enabled");

        // ✅ 수정: CONTROLLER_TYPE이 이미 "unified_mpc"이므로 바로 생성
        unified_controller = std::make_unique<UNIFIED_MPC>(nh);

        // 통합 제어기 사용 시 분리 제어기는 생성하지 않음
        controller = nullptr;
        attitude_controller = nullptr;
    }
    else if (CONTROLLER_TYPE == "cascaded_mpc_v2")
    {
        // 경우 3: Position XY MPC + Attitude+Altitude MPC
        ROS_INFO("[AIRo Control] Cascaded MPC V2 Mode Enabled (Position XY + Attitude+Altitude)");

        position_xy_controller = std::make_unique<POSITION_XY_MPC>(nh);
        attitude_altitude_controller = std::make_unique<ATTITUDE_ALTITUDE_MPC>(nh);

        // 다른 제어기는 사용하지 않음
        controller = nullptr;
        attitude_controller = nullptr;
        unified_controller = nullptr;
    }
    else
    {
        // 기존 로직: 위치 제어기 + (선택적) 자세 제어기
        ROS_INFO("[AIRo Control] Separated Controller Mode");

        if (CONTROLLER_TYPE == "mpc")
        {
            controller = std::make_unique<MPC>(nh);

            if (USE_ATTITUDE_CONTROLLER)
            {
                attitude_controller = std::make_unique<ATTITUDE_MPC>(nh);
            }
        }
        else if (CONTROLLER_TYPE == "backstepping")
        {
            controller = std::make_unique<BACKSTEPPING>(nh);
        }
        else if (CONTROLLER_TYPE == "slidingmode")
        {
            controller = std::make_unique<SLIDINGMODE>(nh);
        }
        else
        {
            ROS_ERROR("[AIRo Control] Invalid controller type!");
        }
    }

    rc_input.set_rc_param(rc_param);
    controller_ref.header.stamp = ros::Time::now();

    // For MPC Preview
    if(auto dummy_mpc = dynamic_cast<MPC*>(controller.get())){
        enable_preview = dummy_mpc->param.enable_preview; // param 은 mpc.cpp 에서 사용하는 namespace 이다. dummy_mpc 에는 MPC 클래스를 가리키는 임시 포인터가 됐다
        if (enable_preview){
            controller_ref_preview.header.stamp = ros::Time::now();
            controller_ref_preview.ref_preview.resize(QUADROTOR_N + 1); // MPC의 궤적 예측 기능에 사용될 controller_ref_preview 메시지의 크기를 미리 할당해두는 추가적인 초기화 작업을 수행
        }
    }

    // 통합 제어기(UNIFIED_MPC)의 Preview 모드 설정 (신규 추가)
    if (CONTROLLER_TYPE == "unified_mpc")
    {
        enable_preview = unified_controller->param.enable_preview;
        if (enable_preview)
        {
            controller_ref_preview.header.stamp = ros::Time::now();
            controller_ref_preview.ref_preview.resize(UNIFIED_OCP_N + 1); // ⚠️ QUADROTOR_N이 아닌 UNIFIED_OCP_N 사용!
            ROS_INFO("[AIRo Control] Unified MPC Preview Mode Enabled (N=%d)", UNIFIED_OCP_N);
        }
    }

    // 경우 3: Cascaded MPC V2의 Preview 모드 설정
    if (CONTROLLER_TYPE == "cascaded_mpc_v2")
    {
        enable_preview = position_xy_controller->param.enable_preview;
        if (enable_preview)
        {
            controller_ref_preview.header.stamp = ros::Time::now();
            controller_ref_preview.ref_preview.resize(POSITION_XY_OCP_N + 1);
            ROS_INFO("[AIRo Control] Cascaded MPC V2 Preview Mode Enabled (N=%d)", POSITION_XY_OCP_N);
        }
    }

    // Wait for vehicle connection
    while(!current_state.connected || !odom_received(ros::Time::now())){
        if (!current_state.connected){
            ROS_WARN_STREAM_THROTTLE(5.0,"[AIRo Control] Not yet connected to vehicle!");
        }
        else {
            ROS_WARN_STREAM_THROTTLE(5.0,"[AIRo Control] Odom not received!");
        }
        ros::Duration(0.05).sleep();
        ros::spinOnce();
    }
    ROS_INFO("[AIRo Control] Connected to vehicle. FSM spinning!");
}

void AIRO_CONTROL_FSM::process(){
    // Step 1: Update varialbes
    current_time = ros::Time::now();
    solve_controller = false;
    fsm_info.is_waiting_for_command = false;

    // Step 2: State machine
    // check_connection()을 통해 MAVROS 연결, RC 수신 등 전반적인 안전을 먼저 확인
    // 수신이 잘되고, RC 수신기에서 kill 인지 확인한다. 뭐하나 false 이면 아무것도 실행안된다. 안전 점검 루틴이라고 보면 된다.
    if (check_connection(current_time)){

        /*
            fsm 함수는 state_fsm 변수의 값을 관리하고, 특정 조건에 따라 다른 상태로 변경(전환)하는 것과
            상태를 전환하지 않는 경우에는, 현재 상태에서 수행해야 할 임무를 지시한다

            case AUTO_TAKEOFF에서는 set_takeoff_land_ref() 함수를 호출하여 상승 목표 지점을 생성하라고 지시
            case POS_COMMAND에서는 set_ref_with_external_command() 함수를 호출하여 외부 궤적을 따라가라고 지시
            case AUTO_HOVER에서는 set_ref_with_rc() 함수를 호출하여 제자리 비행을 유지하라고 지시
        */
        fsm();
    }
    else{
        return;
    }

    // Step 3: Solve position controller if needed
    /*
        fsm() 함수 내부에서 아래 함수들이 호출될 때 solve_controller는 true가 됩니다.
        set_ref()
        set_takeoff_land_ref()
        set_ref_with_rc()
        set_ref_with_external_command()
        set_ref_with_external_command_preview()
        즉, AUTO_TAKEOFF, AUTO_HOVER, AUTO_LAND, POS_COMMAND 상태 중 하나에 있을 때, solve_controller는 true가 됩니다
        solve_controller 가 true이면 MPC가 드론을 제어하며, 계산된 attitude_target이 PX4로 전송
        solve_controller 가 false를 유지하는 유일한 상태는 state_fsm이 RC_MANUAL일 때입니다
        solve_controller 가 false일때, RC_MANUAL 상태임을 의미하며, MPC는 아무 계산도 하지 않고 제어 명령도 보내지 않습니다. 이때 드론은 사용자가 RC 조종기로 직접 조종하게 되며, 비행 제어는 PX4의 내부 수동 모드 로직이 담당

        use_preview 값에 따라 controller->solve() 함수가 controller_ref 또는 controller_ref_preview를 인자로 받아 호출
        controller->solve()는 MPC 최적화 계산을 수행하여, 목표 지점을 따라가기 위한 최적의 attitude_target(목표 자세와 추력)을 계산하여 반환

        set_ref_with_external_command와 _preview의 차이 = controller_ref 와 controller_ref_preview 의 차이
        MPC 에서 계산한 값이 아니라, 외부에서 들어온 목표 궤적 정보이다, y_ref 같은거다
        controller_ref 는 단일 궤적 정보이고
        controller_ref_preview 는 궤적 시퀀스 정보이다


    */

    /*
    기존 코드
    if(solve_controller){
        if (!use_preview){
            attitude_target = controller->solve(local_pose,local_twist,local_accel,controller_ref,battery_state);
        }
        else{
            MPC* dummy_mpc = dynamic_cast<MPC*>(controller.get());
            attitude_target = dummy_mpc->solve(local_pose,local_twist,local_accel,controller_ref_preview,battery_state);
        }
    }
    */
    if (solve_controller)
    {
        // ========================================
        // 경우 1: 통합 제어기 사용 (신규)
        // ========================================
        if (CONTROLLER_TYPE == "unified_mpc")
        {
            // 통합 MPC 호출: 토크 + 추력을 한번에 계산
            if (!use_preview)
            {
                actuator_target = unified_controller->solve(
                    local_pose, local_twist, local_accel,
                    controller_ref, battery_state);
            }
            else
            {
                actuator_target = unified_controller->solve(
                    local_pose, local_twist, local_accel,
                    controller_ref_preview, battery_state);
            }
        }
        // ========================================
        // 경우 3: Cascaded MPC V2 (Position XY + Attitude+Altitude)
        // ========================================
        else if (CONTROLLER_TYPE == "cascaded_mpc_v2")
        {
            
            // Step 1: Position XY MPC 호출 → φ_cmd, θ_cmd 계산
            if (!use_preview)
            {
                attitude_target = position_xy_controller->solve(
                    local_pose, local_twist, controller_ref);
            }
            else
            {
                attitude_target = position_xy_controller->solve(
                    local_pose, local_twist, controller_ref_preview);
            }


            // Step 2: Attitude + Altitude MPC 호출
            if (!use_preview)
            {
                // 단일 목표: z_ref, vz_ref 전달 (내부에서 Preview 생성)
                double z_ref = controller_ref.ref.pose.position.z;
                double vz_ref = controller_ref.ref.twist.linear.z;
                
                actuator_target = attitude_altitude_controller->solve(
                    local_pose, local_twist, attitude_target, z_ref, vz_ref, battery_state);
                
            }
            else
            {
                // Preview 모드: controller_ref_preview에서 z 정보 추출하여 전달
                actuator_target = attitude_altitude_controller->solve(
                    local_pose, local_twist, attitude_target, controller_ref_preview, battery_state);
                
            }
        }
        else
        {
            // ========================================
            // 경우 2: 위치 제어, 위치 + 자세 제어
            // ========================================

            // 2-1. 위치 MPC 호출 -> 목표 자세 계산
            if (!use_preview)
            {
                attitude_target = controller->solve(local_pose, local_twist, local_accel, controller_ref, battery_state);
            }
            else
            {
                MPC *dummy_mpc = dynamic_cast<MPC *>(controller.get());
                attitude_target = dummy_mpc->solve(local_pose, local_twist, local_accel, controller_ref_preview, battery_state); // attitude_target 값은 NEU 쿼터니언 자세
            }

            // 2-2. 자세 제어기 사용 시 추가 계산
            if (USE_ATTITUDE_CONTROLLER)
            {
                // 2. 자세 MPC 호출 -> 목표 토크 계산
                actuator_target = attitude_controller->solve(local_pose, local_twist, attitude_target);

                // 3. 추력 값 합치기
                actuator_target.controls[3] = -1 * attitude_target.thrust;
            }
        }


    }

    // Step 4: Detect if landed
    /*
        목표-실제 고도 차이, 속도 임계값, 시간 유지 이 세가지 조건이 만족해야 land 한거를 판단한다
    */
    land_detector();    

    // Step 5: Publish control commands and fsm state
    /*
    if (state_fsm != RC_MANUAL){
        publish_control_commands(attitude_target,current_time); // ignore 만 하고 그냥 계산한 값을 publish 하는게 전부다
    }
    */
    if (state_fsm != RC_MANUAL)
    {
        if (CONTROLLER_TYPE == "unified_mpc" || CONTROLLER_TYPE == "cascaded_mpc_v2" || USE_ATTITUDE_CONTROLLER)
        {
            // ActuatorControl 메시지 발행 (토크 + 추력)
            publish_control_commands(actuator_target, current_time);
        }
        else
        {
            // AttitudeTarget 메시지 발행 (목표 자세 + 추력)
            publish_control_commands(attitude_target, current_time);
        }
    }

    fsm_info.header.stamp = current_time;
    fsm_info.is_landed = is_landed;
    fsm_info_pub.publish(fsm_info);

    // Step 6: log data if needed
    if (ENABLE_LOGGING){
        if (CONTROLLER_TYPE == "unified_mpc") {
            update_log_unified_mpc();
        }
        else if (CONTROLLER_TYPE == "cascaded_mpc_v2") {
            update_log_cascaded_v2();
        }
        else {
            update_log();
        }
    }

    // Step 7: Reset all variables
	rc_input.enter_fsm = false;
	rc_input.enter_reboot = false;
    use_preview = false;
}

void AIRO_CONTROL_FSM::fsm(){
    switch (state_fsm){
        case RC_MANUAL:{
            // Update is_landed according to external state
            // px4의 armed 상태를 이용해서 land 를 안다. armed 되면 fly 중, disarmed 되면 land 된거다.
            is_landed = !current_state.armed;

            // To AUTO_HOVER
            // rc_input.enter_fsm  이 변수는 사용자가 RC 수신기에서 FSM 스위치를 'OFF'에서 'ON'으로 올리는 그 순간에만 true가 되는 변수
            // FSM 스위치의 채널은 fsm_channel: 5 이거로 fsm_gazebo.yaml 에 설정되어있다.
            // 즉, 드론이 수동으로 비행 중일 때 사용자가 FSM 스위치를 올리면 AUTO_HOVER(자동 제자리 비행) 모드로 진입을 시도
            if (rc_input.enter_fsm && !is_landed){
                if (!odom_received(current_time)){
                    ROS_ERROR_STREAM_THROTTLE(1.0, "[AIRo Control] Reject AUTO_HOVER. No odom or imu!");
                    break;
                }
                if (toggle_offboard(true))
                {
                    // toggle_offboard(true) 함수는 offboard 모드를 진입하기 위한 setpoint streaming 조건을 만족하는지 보고, offboard 로 변경한다.
                    // toggle_offboard(false) 일때는 이전에 어떤 모드였는지(manunal, hover..)등을 기억했다가 offboard 끄고 그 모드로 전환한다.
                    // PX4를 OFFBOARD 모드로 성공적으로 전환하면 다음을 실행합니다.
                    auto_hover_init(); // 현재 드론의 위치를 호버링 목표 지점으로 설정, 현재 위치를 목표로 하버링하고, attitude 는 roll = 0 pitch = 0 yaw = 현재값  // solve_controller 가 true로 바뀐다
                    state_fsm = AUTO_HOVER;
                    ROS_INFO("\033[32m[AIRo Control] RC_MANUAL ==>> AUTO_HOVER\033[32m");
                }
                break;
            }

            // To AUTO_TAKEOFF
            /*
                // 드론이 지상에 착륙해 있는 상태에서, RC 조종기나 외부 명령을 통해 자동 이륙 절차를 시작
                // 자동 이륙하는 조건 :
                // 첫번째, 드론이 지상에(is_landed) 있을 때, 사용자가 FSM(자동 모드) 스위치를 켜고(enter_fsm) 명령(Command) 스위치는 끈(!is_command) 경우
                // 두번째, 드론이 지상에(is_landed) 있고, RC 조종기의 스위치들이 이미 자동 명령을 받을 준비가 된 상태(is_fsm과 is_command가 모두 ON)에서, /airo_control/takeoff_land_trigger 토픽을 통해 외부(예: 미션 컴퓨터)로부터 이륙 명령(takeoff_trigered)이 들어온 경우

                // 자동 이륙 못하는 조건 :
                // !odom_received(current_time)가 참일 때. 드론이 자신의 위치를 모르면 이륙할 수 없습니다
                // twist_norm(local_twist) > REJECT_TAKEOFF_TWIST_THRESHOLD가 참일 때. 드론이 지상에서 일정 속도 이상으로 움직이고 있다면, 불안정한 상태로 간주하여 이륙을 거부
                // WITHOUT_RC 파라미터가 false인데 RC 신호가 수신되지 않으면(!rc_received) 이륙을 거부
                // !rc_input.check_centered()가 참일 때. 사용자의 의도치 않은 조작을 방지하기 위해, 모든 조종기 스틱이 중앙에 위치해야만 이륙 절차를 시작
            */

            else if ((rc_input.enter_fsm && !rc_input.is_command && is_landed)
                  || (takeoff_trigered(current_time) && rc_input.is_fsm && rc_input.is_command && is_landed)){
                if (!odom_received(current_time)){
                    ROS_ERROR_STREAM_THROTTLE(1.0, "[AIRo Control] Reject AUTO_TAKEOFF. No odom or imu!");
                    break;
                }
                if (twist_norm(local_twist) > REJECT_TAKEOFF_TWIST_THRESHOLD){
                    ROS_ERROR_STREAM_THROTTLE(1.0, "[AIRo Control] Reject AUTO_TAKEOFF. Norm Twist=" << twist_norm(local_twist) << "m/s, dynamic takeoff is not allowed!");
                    break;
                }
                if (!rc_received(current_time)){
                    if (WITHOUT_RC){
                        ROS_WARN_STREAM_THROTTLE(1.0,"[AIRo Control] Takeoff without RC. Take extra caution!");
                    }
                    else{
                        ROS_ERROR_STREAM_THROTTLE(1.0,"[AIRo Control] RC not connected. Reject AUTO_TAKEOFF!");
                        break;
                    }
                }
                if ((!rc_input.is_fsm || !rc_input.check_centered()) && rc_received(current_time)){
                    ROS_ERROR("[AIRo Control] Reject AUTO_TAKEOFF. Center the joysticks and enable offboard switch!");
                    while (ros::ok()){
                        ros::Duration(0.1).sleep();
                        ros::spinOnce();
                        if (rc_input.is_fsm && rc_input.check_centered()){
                            current_time = ros::Time::now();
                            break;
                        }
                    }
                }
                /*
                    toggle_offboard(true): PX4에 OFFBOARD 모드 진입을 요청합니다.

                    toggle_arm(true): OFFBOARD 모드 진입 성공 시, 모터 시동(Arm)을 요청합니다.

                    takeoff_land_init(): 이륙 시작 시점의 위치와 시간을 기록합니다. (아래 상세 설명 참고)

                    get_motor_speedup(): 모터를 서서히 가속하여 예열합니다. (아래 상세 설명 참고)

                    if (current_state.armed): 최종적으로 시동이 걸렸는지 다시 한번 확인합니다.

                    state_fsm = AUTO_TAKEOFF;: 모든 절차가 성공하면, FSM 상태를 AUTO_TAKEOFF로 전환하여 다음 루프부터 본격적인 수직 상승 로직을 실행하도록 합니다.
                */
                if (toggle_offboard(true)){
                    if(toggle_arm(true)){
                        // Wait for several seconds to warn prople
                        takeoff_land_init(); // 이륙 시작 시점의 위치와 시간을 기록
                        get_motor_speedup(); // 모터를 서서히 가속하여 예열
                        if (current_state.armed){
                            state_fsm = AUTO_TAKEOFF;
                            ROS_INFO("\033[32m[AIRo Control] RC_MANUAL ==>> AUTO_TAKEOFF\033[32m");
                            break;
                        }
                        else{
                            ROS_ERROR("[AIRo Control] Takeoff failed! Vehicle cannot arm!");
                        }
                    }
                }
                break;
            }

            // Try to reboot
            else if (rc_input.enter_reboot && is_landed){
                if (current_state.armed){
                    ROS_ERROR("[AIRo Control] Reject reboot! Disarm the vehicle first!");
                    break;
                }
                reboot();
            }

            else{
                ROS_INFO_STREAM_THROTTLE(5.0,"[AIRo Control] Waiting for commands in RC_MANUAL mode!");
            }

            break;
        }

        case AUTO_TAKEOFF:{
            // To RC_MANUAL
            /*
                !rc_input.is_fsm: 조종사가 RC 조종기의 FSM(자동 모드) 스위치를 내렸을 경우
                !odom_received(current_time): 드론의 위치/속도 정보(Odometry) 수신이 끊겼을 경우
                !current_state.armed: PX4 내부의 다른 안전장치에 의해 모터 시동(Arm)이 꺼졌을 경우

                한가지 경우라도 되면, FSM 상태를 즉시 RC_MANUAL로 변경과 PX4에 OFFBOARD 모드 해제를 요청
            */
            if (!rc_input.is_fsm || !odom_received(current_time) || !current_state.armed){
                state_fsm = RC_MANUAL;
                toggle_offboard(false);
                if(!rc_input.is_fsm){
                ROS_INFO("\033[32m[AIRo Control] AUTO_TAKEOFF ==>> RC_MANUAL\033[32m");
                }
                else if(!odom_received(current_time)){
                ROS_ERROR("[AIRo Control] No odom or imu! Switching to RC_MANUAL mode.");
                }
                else{
                ROS_WARN("[AIRo Control] Vehicle disarmed!");
                ROS_INFO("\033[32m[AIRo Control] AUTO_TAKEOFF ==>> RC_MANUAL\033[32m");
                }
            }
            else{
                // Reach the desired height
                /*
                    takeoff_land_pose.pose.position.z 는 takeoff_land_init 에서 기록한거다, 이륙 시작 고도
                    TAKEOFF_HEIGHT: fsm_gazebo.yaml 파일에 설정된 목표 이륙 높이, TAKEOFF_HEIGHT가 1.0으로 설정되어 있다면, 어디서 출발하든 상관없이 현재 위치에서 1m를 더 상승하는 것이 목표다
                    이 조건문은 드론의 현재 절대 고도(local_pose.pose.position.z)가 목표 절대 고도(이륙 시작 고도 + 목표 상승 높이)를 넘어섰는지 확인 후
                    이륙 완료 조건이 true가 되는 바로 그 순간, auto_hover_init() 함수가 호출되면서 그 순간을 hovering 지점으로 저장한다
                */
                if (local_pose.pose.position.z > (takeoff_land_pose.pose.position.z + TAKEOFF_HEIGHT)){
                    auto_hover_init(); // 현재 드론의 위치를 호버링 목표 지점으로 설정, 현재 위치를 목표로 하버링하고, attitude 는 roll = 0 pitch = 0 yaw = 현재값 // solve_controller 가 true로 바뀐다.
                    state_fsm = AUTO_HOVER;
                    ROS_INFO("\033[32m[AIRo Control] AUTO_TAKEOFF ==>> AUTO_HOVER\033[32m");
                }
                // Send takeoff reference
                else{
                    set_takeoff_land_ref(TAKEOFF_LAND_SPEED);   // solve_controller 가 true로 바뀐다
                }
            }

            break;
        }

        case AUTO_HOVER:{
            // To RC_MANUAL
            /*
                !rc_input.is_fsm: 조종사가 RC 조종기의 FSM(자동 모드) 스위치를 내렸을 경우
                !odom_received(current_time): 드론의 위치/속도 정보(Odometry) 수신이 끊겼을 경우
                !current_state.armed: PX4 내부의 다른 안전장치에 의해 모터 시동(Arm)이 꺼졌을 경우

                한가지 경우라도 되면, FSM 상태를 즉시 RC_MANUAL로 변경과 PX4에 OFFBOARD 모드 해제를 요청
            */
            if (!rc_input.is_fsm || !odom_received(current_time) || !current_state.armed){
                state_fsm = RC_MANUAL;
                toggle_offboard(false);
                if(!rc_input.is_fsm){
                ROS_INFO("\033[32m[AIRo Control] AUTO_TAKEOFF ==>> RC_MANUAL\033[32m");
                }
                else if(!odom_received(current_time)){
                ROS_ERROR("[AIRo Control] No odom or imu! Switching to RC_MANUAL mode.");
                }
                else{
                ROS_WARN("[AIRo Control] Vehicle disarmed!");
                ROS_INFO("\033[32m[AIRo Control] AUTO_TAKEOFF ==>> RC_MANUAL\033[32m");
                }
            }

            // To AUTO_LAND
            /*
                외부에서 착륙 명령(land_trigered)이 들어왔고, RC 조종기의 명령 스위치가 ON(is_command) 상태일 때
            */
            else if (land_trigered(current_time) && rc_input.is_command){
                if (external_command_received(current_time)){
                    ROS_WARN_STREAM_THROTTLE(1.0,"[AIRo Control] Reject AUTO_LAND mode. Stop sending external commands and try again!");
                }
                else{
                    takeoff_land_init(); // 착륙 시작 시점의 위치와 시간을 기록
                    state_fsm = AUTO_LAND;
                    ROS_INFO("\033[32m[AIRo Control] AUTO_HOVER ==>> AUTO_LAND\033[32m");
                }
            }

            // To POS_COMMAND
            /*
                외부로부터 단일 목표 지점(external_command) 또는 예측 궤적(external_command_preview) 메시지가 수신되었고, 
                RC 조종기의 명령 스위치가 ON(is_command) 상태
            */
            else if ((external_command_preview_received(current_time) && rc_input.is_command && enable_preview) ||
                    (external_command_received(current_time) && rc_input.is_command)){
                state_fsm = POS_COMMAND;
                ROS_INFO("\033[32m[AIRo Control] AUTO_HOVER ==>> POS_COMMAND\033[32m");
            }

            // Disarm
            /*
                land_detector() 함수 등에 의해 드론이 이미 지상에 착륙한 것으로 판단될 경우
            */
            else if (is_landed){
                motor_idle_and_disarm(); // 모터 시동을 끄고, 최종적으로 RC_MANUAL 상태로 돌아갑니다
                ROS_INFO("\033[32m[AIRo Control] AUTO_HOVER ==>> RC_MANUAL\033[32m");
                break;
            }

            // AUTO_HOVER
            /*
                set_ref_with_rc 함수를 호출하여 현재 호버링 위치를 유지하도록 목표 지점(controller_ref)을 계속 갱신합니다.
                또한 이 함수는 조종사가 조이스틱을 미세하게 움직여 호버링 위치를 조금씩 옮길 수 있게 해주는 기능도 포함
            */
            set_ref_with_rc();  // solve_controller 가  true 로 바뀐다
            if (rc_input.is_command){
                fsm_info.is_waiting_for_command = true;
            }

            break;
        }

        case AUTO_LAND:{
            // To RC_MANUAL
            if (!rc_input.is_fsm || !odom_received(current_time) || !current_state.armed){
                state_fsm = RC_MANUAL;
                toggle_offboard(false);
                if(!rc_input.is_fsm){
                ROS_INFO("\033[32m[AIRo Control] AUTO_TAKEOFF ==>> RC_MANUAL\033[32m");
                }
                else if(!odom_received(current_time)){
                ROS_ERROR("[AIRo Control] No odom or imu! Switching to RC_MANUAL mode.");
                }
                else{
                ROS_WARN("[AIRo Control] Vehicle disarmed!");
                ROS_INFO("\033[32m[AIRo Control] AUTO_TAKEOFF ==>> RC_MANUAL\033[32m");
                }
            }

            // To AUTO_HOVER
            else if (!rc_input.is_command){
                auto_hover_init(); // solve_controller 가 true로 바뀐다.
                state_fsm = AUTO_HOVER;
                ROS_INFO("\033[32m[AIRo Control] AUTO_LAND ==>> AUTO_HOVER\033[32m");
            }

            // Send land reference
            else if (!is_landed){
                set_takeoff_land_ref(-TAKEOFF_LAND_SPEED); // solve_controller 가 true로 바뀐다.
            }
            // Disarm vehicle
            else{
                motor_idle_and_disarm();
                ROS_INFO("\033[32m[AIRo Control] AUTO_LAND ==>> RC_MANUAL\033[32m");
            }

            break;            
        }

        case POS_COMMAND:{
            // To RC_MANUAL
            if (!rc_input.is_fsm || !odom_received(current_time) || !current_state.armed){
                state_fsm = RC_MANUAL;
                toggle_offboard(false);
                if(!rc_input.is_fsm){
                ROS_INFO("\033[32m[AIRo Control] AUTO_TAKEOFF ==>> RC_MANUAL\033[32m");
                }
                else if(!odom_received(current_time)){
                ROS_ERROR("[AIRo Control] No odom or imu! Switching to RC_MANUAL mode.");
                }
                else{
                ROS_WARN("[AIRo Control] Vehicle disarmed!");
                ROS_INFO("\033[32m[AIRo Control] AUTO_TAKEOFF ==>> RC_MANUAL\033[32m");
                }
            }

            // To AUTO_HOVER
            /*
                !rc_input.is_command : 조종사가 수동으로 명령을 중단했을 때
                (!external_command_received(current_time) && !external_command_preview_received(current_time)) : 외부 명령 스트림이 끊겼을 때
                (external_command_preview_received(current_time) && !enable_preview) : 컨트롤러 설정과 수신된 명령 타입이 맞지 않을 때
            */
            else if (!rc_input.is_command || 
            (!external_command_received(current_time) && !external_command_preview_received(current_time)) ||
            (external_command_preview_received(current_time) && !enable_preview)){
                auto_hover_init(); // solve_controller 가 true로 바뀐다.
                state_fsm = AUTO_HOVER;
                ROS_INFO("\033[32m[AIRo Control] POS_COMMAND ==>> AUTO_HOVER\033[32m");  
            }

            // Follow command
            else{
                if(external_command_preview_received(current_time)){
                    set_ref_with_external_command_preview(); // solve_controller 가 true로 바뀐다.
                    use_preview = true;
                }
                else{
                    set_ref_with_external_command(); // solve_controller 가 true로 바뀐다.
                }
            }
            break;
        }
    }
}

bool AIRO_CONTROL_FSM::check_connection(const ros::Time& time){
    // Connected to vehicle
    // current_state 이거는 MAROS 에서 /mavors/state 의 토픽에서 받아온 데이터다.
    // is_connected 는 제시간안에 mavros랑 ros랑 잘 연결되어있는지 타임 아웃(ros.time - mavros 마지막 수신 시간 < 1.5sec)을 통해  state_received 로 구하고, 
    // current_state 로 mavros 랑 px4가 잘 연결됬는지 본다.
    bool is_connected = state_received(time) && current_state.connected;
    if (!is_connected){
        ROS_ERROR_STREAM_THROTTLE(1.0,"[AIRo Control] Connection to FCU lost! FSM reset to RC_MANUAL mode!");
        state_fsm = RC_MANUAL;
    }

    // Kill switch engaged
    // RC 조종기의 킬 스위치가 켜져 있는지도 확인합니다
    bool is_killed = rc_received(time) && rc_input.is_killed;
    if (is_killed){
        ROS_ERROR_STREAM_THROTTLE(1.0,"[AIRo Control] Kill switch engaged. FSM reset to RC_MANUAL mode!");
        state_fsm = RC_MANUAL;
    }

    return is_connected && !is_killed;
}

void AIRO_CONTROL_FSM::publish_control_commands(const mavros_msgs::AttitudeTarget& target, const ros::Time& time){
    /*
        함수에 target이라는 인자를 전달했지만, 실제로는 함수 외부에서 이미 값이 바뀐 멤버 변수 attitude_target을 그대로 사용하고 있습니다.
        기능적으로는 문제가 없지만, 인자를 받아서 쓰지 않기 때문에 불필요하고 혼란을 줄 수 있는 코드인 것은 맞습니다

        mavros_msgs::AttitudeTarget 아 이 메세지 형태는 orientation 과 body_rate thrust를 보낼수가 있는데
        나는 거기서 body_rate를 안 보내겠다는거고 나는 이거를 계산한게 아니다라는걸 알려주는거다

        mavros_msgs::ActuatorControl
        개별 토크(torque_x, y, z)와 추력을 직접적으로 명령하기 위해서는 mavros_msgs/ActuatorControl 메시지를 사용해야 합니다

        mavros_msgs::AttitudeTarget의 thrust
        토픽 이름: /mavros/setpoint_raw/attitude
        이 thrust는 **목표 자세(orientation) 또는 목표 각속도(body_rate)**와 함께 PX4의 **내부 자세 제어기(Attitude Controller)**로 전달
        ROS 노드 → AttitudeTarget (thrust) → PX4 자세 제어기 → PX4 믹서 → 모터

        mavros_msgs::ActuatorControl의 thrust
        토픽 이름: /mavros/actuator_control
        이 thrust는 **목표 토크(torque_x, y, z)**와 함께 PX4의 내부 자세 제어기를 우회하고, 컨트롤 할당기(Mixer)로 직접 전달
        ROS 노드 → ActuatorControl (thrust) → PX4 믹서 → 모터
    */
   
    attitude_target.header.stamp = time;
    attitude_target.header.frame_id = std::string("FCU");
    attitude_target.type_mask = mavros_msgs::AttitudeTarget::IGNORE_ROLL_RATE |
                mavros_msgs::AttitudeTarget::IGNORE_PITCH_RATE |
                mavros_msgs::AttitudeTarget::IGNORE_YAW_RATE;

    setpoint_pub.publish(attitude_target);
}

// 새로 추가된 함수 (ActuatorControl 발행용)
void AIRO_CONTROL_FSM::publish_control_commands(const mavros_msgs::ActuatorControl& target, const ros::Time& time)
{
    // actuator_target.controls = target.controls;  // 배열 복사
    
    // 타임스탬프와 group_mix 설정
    actuator_target.header.stamp = time;
    actuator_target.group_mix = mavros_msgs::ActuatorControl::PX4_MIX_FLIGHT_CONTROL;
    
    actuator_pub.publish(actuator_target);
}

bool AIRO_CONTROL_FSM::toggle_offboard(bool flag){
	mavros_msgs::SetMode offboard_setmode;
    mavros_msgs::AttitudeTarget dummy_target;
    dummy_target.thrust = 0.0;
    dummy_target.orientation.w = 1.0;
    dummy_target.orientation.x = 0.0;
    dummy_target.orientation.y = 0.0;
    dummy_target.orientation.z = 0.0;

	if (flag){
		previous_state = current_state;
        // OFFBOARD 모드로 들어가기 직전의 비행 모드(예: "MANUAL", "POSCTL")를 previous_state 변수에 저장합니다. 나중에 toggle_offboard(false)가 호출될 때 이 저장된 모드로 안전하게 복귀하기 위함입니다
        if (previous_state.mode == "OFFBOARD"){
            previous_state.mode = "MANUAL"; // Not allowed
        }
		offboard_setmode.request.custom_mode = "OFFBOARD";

        // Start by streaming setpoints
        // PX4는 외부 컴퓨터로부터 최소 0.5초 이상 꾸준히 제어 목표값(setpoint)이 수신되고 있어야만 OFFBOARD 모드 진입을 허용합니다. 이는 통신이 불안정한 상태에서 제어권을 넘겨받는 위험을 방지하기 위한 안전장치입니다
        for(int i = 10; ros::ok() && i > 0; --i){
            setpoint_pub.publish(attitude_target);
            ros::spinOnce();
            ros::Duration(0.01).sleep();
        }

        ros::Time offboard_start;
        // while 루프의 시간 제한 조건이 항상 참이므로, 이 루프는 2초 후에 끝나지 않습니다. 루프가 끝나는 유일한 경우는 모드 변경에 성공하거나(return true;), 사용자가 Ctrl+C로 roslaunch를 강제 종료하는 경우뿐입니다.
        // ros::Time offboard_start = ros::Time::now();
        while(ros::ok() && (ros::Time::now() - offboard_start).toSec() > 2.0){

        // while(ros::ok() && (ros::Time::now() - offboard_start).toSec() < 2.0){
            // 이 while 루프는 /mavros/set_mode ROS 서비스를 계속해서 호출하여 PX4에게 "OFFBOARD 모드로 변경해달라"고 요청합니다
            if (setmode_srv.call(offboard_setmode) && offboard_setmode.response.mode_sent){
                ROS_INFO_STREAM_THROTTLE(1.0,"[AIRo Control] Offboard mode enabled!");
                return true;
            }
            setpoint_pub.publish(attitude_target);
            ros::spinOnce();
            ros::Duration(0.01).sleep();
        }
        ROS_ERROR_STREAM_THROTTLE(1.0,"[AIRo Control] Can not enable offboard mode!");
        return false;
	}
	else{
        // toggle_offboard(false) 를 호출 시, 이 경우는 OFFBOARD 모드를 끄고, previous_state 에서 저장해 두었던 이전 모드로 복귀하는 과정입니다.
        offboard_setmode.request.custom_mode = previous_state.mode;
		if (!(setmode_srv.call(offboard_setmode) && offboard_setmode.response.mode_sent)){
			ROS_ERROR_STREAM_THROTTLE(1.0,"[AIRo Control] Exit OFFBOARD rejected by PX4!");
			return false;
		}
        else{
            ROS_WARN("[AIRo Control] Exiting OFFBOARD mode!");
        }
	}
	return true;
}

bool AIRO_CONTROL_FSM::toggle_arm(bool flag){
	mavros_msgs::CommandBool arm_cmd;
	arm_cmd.request.value = flag;

	if (!(arm_srv.call(arm_cmd) && arm_cmd.response.success)){
		if (flag)
			ROS_ERROR_STREAM_THROTTLE(1.0,"[AIRo Control] Arm rejected by PX4!");
		else
			ROS_ERROR_STREAM_THROTTLE(1.0,"[AIRo Control] Disarm rejected by PX4!");

		return false;
	}

    if (flag){
        ROS_WARN_STREAM_THROTTLE(1.0,"[AIRo Control] Vehicle arming!");
    }
    else{
        ROS_WARN_STREAM_THROTTLE(1.0,"[AIRo Control] Vehicle disarmed!");
    }
    
	return true; 
}

void AIRO_CONTROL_FSM::get_motor_speedup(){
    while(ros::ok() && (current_time - takeoff_land_time).toSec() < MOTOR_SPEEDUP_TIME){
        double delta_t = (current_time - takeoff_land_time).toSec();

        // ✅ 수정: 제어기 타입에 따라 hover_thrust 가져오기
        double hover_thrust = 0.0;
        if (CONTROLLER_TYPE == "unified_mpc")
        {
            hover_thrust = unified_controller->get_hover_thrust();
        }
        else if (CONTROLLER_TYPE == "cascaded_mpc_v2")
        {
            hover_thrust = attitude_altitude_controller->get_hover_thrust();
        }
        else
        {
            hover_thrust = controller->get_hover_thrust();
        }

        double ref_thrust = (delta_t / MOTOR_SPEEDUP_TIME) * hover_thrust * 0.65 + 0.005;
        // 나중에 내 모델에 맞게 mpc_gazebo.yaml 에서 hover_thrust 를 구해야할듯

        attitude_target.thrust = ref_thrust;
        attitude_target.orientation.w = takeoff_land_pose.pose.orientation.w;
        attitude_target.orientation.x = takeoff_land_pose.pose.orientation.x;
        attitude_target.orientation.y = takeoff_land_pose.pose.orientation.y;
        attitude_target.orientation.z = takeoff_land_pose.pose.orientation.z;

        publish_control_commands(attitude_target,current_time);
        ros::Duration(0.01).sleep();
        ros::spinOnce();
        current_time = ros::Time::now();
    }
}

void AIRO_CONTROL_FSM::set_ref(const geometry_msgs::PoseStamped& pose){
    // 외란으로 인해 현재 드론의 자세가 (roll=5°, pitch=-3°, yaw=45°)가 되었다고 가정합시다. set_ref가 호출되면 목표 자세는 (roll=0°, pitch=0°, yaw=45°)로 설정됩니다
    
    controller_ref.header.stamp = pose.header.stamp;
    geometry_msgs::Pose dummy_pose;
    dummy_pose.position = pose.pose.position;
    dummy_pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0.0, 0.0, extract_yaw_from_quaternion(pose.pose.orientation));

    controller_ref.ref.pose = dummy_pose;
    controller_ref.ref.twist.linear.x = 0;
    controller_ref.ref.twist.linear.y = 0;
    controller_ref.ref.twist.linear.z = 0;
    controller_ref.ref.accel.linear.x = 0;
    controller_ref.ref.accel.linear.y = 0;
    controller_ref.ref.accel.linear.z = 0;

    solve_controller = true;
}

void AIRO_CONTROL_FSM::set_takeoff_land_ref(const double speed){
    current_time = ros::Time::now();
    double delta_t = (current_time - takeoff_land_time).toSec() - (speed > 0 ? MOTOR_SPEEDUP_TIME : 0);
    geometry_msgs::PoseStamped takeoff_land_ref;
    takeoff_land_ref.header.stamp = current_time;
    takeoff_land_ref.pose.position.x = takeoff_land_pose.pose.position.x;
    takeoff_land_ref.pose.position.y = takeoff_land_pose.pose.position.y;
    takeoff_land_ref.pose.position.z = takeoff_land_pose.pose.position.z + speed * delta_t;
    takeoff_land_ref.pose.position = check_safety_volumn(takeoff_land_ref.pose.position);
    takeoff_land_ref.pose.orientation = takeoff_land_pose.pose.orientation;

	set_ref(takeoff_land_ref);
}

void AIRO_CONTROL_FSM::set_ref_with_rc(){
    current_time = ros::Time::now();
    double delta_t = (current_time - last_hover_time).toSec();
    geometry_msgs::PoseStamped rc_ref;
    double rc_psi, controller_psi;

    controller_psi = extract_yaw_from_quaternion(controller_ref.ref.pose.orientation);
    rc_ref.header.stamp = current_time;
    rc_ref.pose.position.x = controller_ref.ref.pose.position.x + rc_input.channel[rc_param.PITCH_CHANNEL-1]*HOVER_MAX_VELOCITY*delta_t*(rc_param.REVERSE_PITCH ? -1 : 1);
    rc_ref.pose.position.y = controller_ref.ref.pose.position.y - rc_input.channel[rc_param.ROLL_CHANNEL-1]*HOVER_MAX_VELOCITY*delta_t*(rc_param.REVERSE_ROLL ? -1 : 1);
    rc_ref.pose.position.z = controller_ref.ref.pose.position.z + rc_input.channel[rc_param.THROTTLE_CHANNEL-1]*HOVER_MAX_VELOCITY*delta_t*(rc_param.REVERSE_THROTTLE ? -1 : 1);
    rc_psi = controller_psi - rc_input.channel[rc_param.YAW_CHANNEL-1]*HOVER_MAX_YAW_RATE*delta_t*(rc_param.REVERSE_YAW ? -1 : 1);

    rc_ref.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0.0, 0.0, rc_psi);
    rc_ref.pose.position = check_safety_volumn(rc_ref.pose.position);
    set_ref(rc_ref);
    last_hover_time = current_time;
}

void AIRO_CONTROL_FSM::set_ref_with_external_command(){
    controller_ref.header = external_command.header;
    controller_ref.ref.pose.position = check_safety_volumn(external_command.ref.pose.position);
    controller_ref.ref.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0.0, 0.0, extract_yaw_from_quaternion(external_command.ref.pose.orientation));
    controller_ref.ref.twist = external_command.ref.twist;
    controller_ref.ref.accel = external_command.ref.accel;

    solve_controller = true;
    fsm_info.is_waiting_for_command = true;
}

void AIRO_CONTROL_FSM::set_ref_with_external_command_preview(){
    /*
        /airo_control/setpoint_preview 토픽에서 들어온 궤적 시퀀스를 external_command_preview 여기에 저장후
        이 함수에서 external_command_preview 의 데이터를 controller_ref_preview 에 담는다
    */
    controller_ref_preview.header = external_command_preview.header;
    
    // CONTROLLER_TYPE에 따라 적절한 horizon 사용
    int horizon_size;
    if (CONTROLLER_TYPE == "unified_mpc") {
        horizon_size = UNIFIED_OCP_N;
    } else if (CONTROLLER_TYPE == "cascaded_mpc_v2") {
        horizon_size = POSITION_XY_OCP_N;  // Outer MPC의 horizon 사용
    } else {
        horizon_size = QUADROTOR_N;
    }
    
    for(int i = 0; i < horizon_size + 1; i++){
        controller_ref_preview.ref_preview[i].pose.position = check_safety_volumn(external_command_preview.ref_preview[i].pose.position);
        controller_ref_preview.ref_preview[i].pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0.0, 0.0, extract_yaw_from_quaternion(external_command_preview.ref_preview[i].pose.orientation));
        controller_ref_preview.ref_preview[i].twist = external_command_preview.ref_preview[i].twist;
        controller_ref_preview.ref_preview[i].accel = external_command_preview.ref_preview[i].accel;
    }

    solve_controller = true;
    fsm_info.is_waiting_for_command = true;
}

double AIRO_CONTROL_FSM::extract_yaw_from_quaternion(const geometry_msgs::Quaternion& quaternion){
    tf::Quaternion tf_quaternion;
    tf::quaternionMsgToTF(quaternion,tf_quaternion);
    double phi,theta,psi;
    tf::Matrix3x3(tf_quaternion).getRPY(phi, theta, psi);
    return psi;
}

void AIRO_CONTROL_FSM::land_detector(){
	static ros::Time time_C12_reached;
	static bool is_last_C12_satisfy;

	if (is_landed){
		time_C12_reached = ros::Time::now();
		is_last_C12_satisfy = false;
	}

	if (state_fsm == STATE_FSM::AUTO_TAKEOFF || state_fsm == STATE_FSM::POS_COMMAND){
		is_landed = false;
	}
    if (state_fsm == STATE_FSM::RC_MANUAL || state_fsm == STATE_FSM::AUTO_TAKEOFF || state_fsm == STATE_FSM::POS_COMMAND){
        return; // No need of other decisions
    }

	// Land_detector parameters
	constexpr double POSITION_DEVIATION = -1.0; // Constraint 1: target position below real position for POSITION_DEVIATION meters.
    constexpr double VELOCITY_THRESHOLD = 0.25; // Constraint 2: velocity below VELOCITY_THRESHOLD m/s.
	constexpr double TIME_KEEP = 2.0; // Constraint 3: Constraint 1&2 satisfied for TIME_KEEP seconds.

	if (!is_landed){
		bool C12_satisfy = (controller_ref.ref.pose.position.z - local_pose.pose.position.z) < POSITION_DEVIATION && twist_norm(local_twist) < VELOCITY_THRESHOLD;
        if (C12_satisfy && !is_last_C12_satisfy){
			time_C12_reached = ros::Time::now();
		}
		else if (C12_satisfy && is_last_C12_satisfy){
			if ((ros::Time::now() - time_C12_reached).toSec() > TIME_KEEP){ //Constraint 3 reached
				is_landed = true;
			}
		}
		is_last_C12_satisfy = C12_satisfy;
	}
}

void AIRO_CONTROL_FSM::motor_idle_and_disarm(){
    double last_disarm_time = 0;
    while(ros::ok()){
        ros::spinOnce();
        current_time = ros::Time::now();
        if (current_extended_state.landed_state == mavros_msgs::ExtendedState::LANDED_STATE_ON_GROUND){ // CONTROL allows disarm after this
            if (current_time.toSec() - last_disarm_time > 1.0){
                if (toggle_arm(false)){ // Successful disarm
                    state_fsm = RC_MANUAL;
                    toggle_offboard(false); // Toggle off offboard after disarm
                    break;
                }
                last_disarm_time = current_time.toSec();
            }
        }
        else{            
            attitude_target.thrust = 0.03;
            attitude_target.orientation.w = local_pose.pose.orientation.w;
            attitude_target.orientation.x = local_pose.pose.orientation.x;
            attitude_target.orientation.y = local_pose.pose.orientation.y;
            attitude_target.orientation.z = local_pose.pose.orientation.z;
            publish_control_commands(attitude_target,current_time);
        }
        ros::Duration(0.05).sleep();
    }
}

void AIRO_CONTROL_FSM::takeoff_land_init(){
    takeoff_land_pose = local_pose;
    takeoff_land_time = current_time;
}

void AIRO_CONTROL_FSM::auto_hover_init(){
    last_hover_time = current_time;
    set_ref(local_pose);
}

geometry_msgs::Point AIRO_CONTROL_FSM::check_safety_volumn(const geometry_msgs::Point& ref_point){
    if (CHECK_SAFETY_VOLUMN){
        geometry_msgs::Point safe_point;

        if(ref_point.x < SAFETY_VOLUMN[0]){ // x_ref < x_min
            safe_point.x = SAFETY_VOLUMN[0];
            ROS_WARN_STREAM_THROTTLE(1.0,"[AIRo Control] X command too small!");
        }
        else if (ref_point.x > SAFETY_VOLUMN[1]){ // x_ref > x_max
            safe_point.x = SAFETY_VOLUMN[1];
            ROS_WARN_STREAM_THROTTLE(1.0,"[AIRo Control] X command too large!");
        }
        else safe_point.x = ref_point.x; // x_min < x_ref < x_max

        if(ref_point.y < SAFETY_VOLUMN[2]){ // y_ref < y_min
            safe_point.y = SAFETY_VOLUMN[2];
            ROS_WARN_STREAM_THROTTLE(1.0,"[AIRo Control] Y command too small!");
        }
        else if (ref_point.y > SAFETY_VOLUMN[3]){ // y_ref > y_max
            safe_point.y = SAFETY_VOLUMN[3];
            ROS_WARN_STREAM_THROTTLE(1.0,"[AIRo Control] Y command too large!");
        }
        else safe_point.y = ref_point.y; // y_min < y_ref < y_max

        if (ref_point.z > SAFETY_VOLUMN[4]){ // z_ref > z_max
            safe_point.z = SAFETY_VOLUMN[4];
            ROS_WARN_STREAM_THROTTLE(1.0,"[AIRo Control] Z command too large!");
        }
        else safe_point.z = ref_point.z; // z_ref < z_max

        return safe_point;
    }
    else{
        return ref_point;
    }

}

void AIRO_CONTROL_FSM::pose_cb(const geometry_msgs::PoseStamped::ConstPtr& msg){
    local_pose.header.stamp = msg->header.stamp;
    local_pose.pose = msg->pose;
}

void AIRO_CONTROL_FSM::twist_cb(const geometry_msgs::TwistStamped::ConstPtr& msg){
    local_twist.header.stamp = msg->header.stamp;
    local_twist.twist = msg->twist;
}

void AIRO_CONTROL_FSM::imu_cb(const sensor_msgs::Imu::ConstPtr& msg){
    local_accel.header = msg->header;
    local_accel.accel.linear = msg->linear_acceleration;
    local_accel.accel.angular = msg->angular_velocity;
}

void AIRO_CONTROL_FSM::state_cb(const mavros_msgs::State::ConstPtr& msg){
    current_state = *msg;
}

void AIRO_CONTROL_FSM::extended_state_cb(const mavros_msgs::ExtendedState::ConstPtr& msg){
    current_extended_state = *msg;
}

void AIRO_CONTROL_FSM::rc_input_cb(const mavros_msgs::RCIn::ConstPtr& msg){
    if(!WITHOUT_RC){
        rc_input.process(msg);
    }
}

void AIRO_CONTROL_FSM::external_command_cb(const airo_message::ReferenceStamped::ConstPtr& msg){
    external_command.header.stamp = msg->header.stamp;
    external_command.ref.pose = msg->ref.pose;
    external_command.ref.twist = msg->ref.twist;
    external_command.ref.accel = msg->ref.accel;
    if (msg->ref.pose.orientation.w == 0.0 && msg->ref.pose.orientation.x == 0.0 && msg->ref.pose.orientation.y == 0.0 && msg->ref.pose.orientation.z == 0.0){
        external_command.ref.pose.orientation.w = 1.0;
    }
}

void AIRO_CONTROL_FSM::external_command_preview_cb(const airo_message::ReferencePreview::ConstPtr& msg){
    // CONTROLLER_TYPE에 따라 적절한 horizon 사용
    int horizon_size;
    if (CONTROLLER_TYPE == "unified_mpc") {
        horizon_size = UNIFIED_OCP_N;
    } else if (CONTROLLER_TYPE == "cascaded_mpc_v2") {
        horizon_size = POSITION_XY_OCP_N;  // Outer MPC의 horizon 사용
    } else {
        horizon_size = QUADROTOR_N;
    }
    
    if(msg->ref_preview.size() == horizon_size + 1){
        external_command_preview.header = msg->header;
        external_command_preview.ref_preview = msg->ref_preview;
        for (int i = 0; i < msg->ref_preview.size(); i++){
            if (msg->ref_preview[i].pose.orientation.w == 0.0 && msg->ref_preview[i].pose.orientation.x == 0.0 && msg->ref_preview[i].pose.orientation.y == 0.0 && msg->ref_preview[i].pose.orientation.z == 0.0){
                external_command_preview.ref_preview[i].pose.orientation.w = 1.0;
            } 
        }
    }
    else{
        ROS_ERROR_STREAM_THROTTLE(1.0,"[AIRo Control] Reference preview size should be " << (horizon_size + 1) <<" but received " << msg->ref_preview.size() << "!");
    }
}

void AIRO_CONTROL_FSM::takeoff_land_cb(const airo_message::TakeoffLandTrigger::ConstPtr& msg){
    takeoff_land_trigger.header.stamp = msg->header.stamp;
    takeoff_land_trigger.takeoff_land_trigger = msg->takeoff_land_trigger;
}

void AIRO_CONTROL_FSM::battery_state_cb(const sensor_msgs::BatteryState::ConstPtr& msg){
    battery_state.current = msg->current;
    battery_state.header = msg->header;
    battery_state.percentage = msg->percentage;
    battery_state.voltage = msg->voltage;
}

bool AIRO_CONTROL_FSM::state_received(const ros::Time& time){
    bool have_state = (time - current_state.header.stamp).toSec() < STATE_TIMEOUT;
    if (!have_state){
        ROS_ERROR_STREAM_THROTTLE(1.0, "[AIRo Control] No MAVROS state received!");
        ROS_ERROR_STREAM_THROTTLE(1.0, "[AIRo Control] " << (time - current_state.header.stamp).toSec() << "s since last state message!");
    }
    return have_state;
}

bool AIRO_CONTROL_FSM::rc_received(const ros::Time& time){
    return (time - rc_input.stamp).toSec() < RC_TIMEOUT;
}

bool AIRO_CONTROL_FSM::odom_received(const ros::Time& time){
    bool have_odom = (time - local_pose.header.stamp).toSec() < ODOM_TIMEOUT && 
    (time - local_twist.header.stamp).toSec() < ODOM_TIMEOUT;
    // if (!have_odom){
    //     ROS_ERROR_STREAM_THROTTLE(1.0, "[AIRo Control] No odom received!");
    //     ROS_ERROR_STREAM_THROTTLE(1.0, "[AIRo Control] " << (time - local_pose.header.stamp).toSec() << "s since last pose message!");
    //     ROS_ERROR_STREAM_THROTTLE(1.0, "[AIRo Control] " << (time - local_twist.header.stamp).toSec() << "s since last twist message!");
    // }
    return have_odom;
}

bool AIRO_CONTROL_FSM::external_command_received(const ros::Time& time){
    return (time - external_command.header.stamp).toSec() < COMMAND_TIMEOUT;
}

bool AIRO_CONTROL_FSM::external_command_preview_received(const ros::Time& time){
    /*
        /airo_control/setpoint_preview 토픽에서 들어온 궤적 시퀀스를 external_command_preview 여기에 저장한다
    */
    return (time - external_command_preview.header.stamp).toSec() < COMMAND_TIMEOUT;
}

bool AIRO_CONTROL_FSM::takeoff_land_received(const ros::Time& time){
    return (time - takeoff_land_trigger.header.stamp).toSec() < COMMAND_TIMEOUT;
}

bool AIRO_CONTROL_FSM::battery_status_received(const ros::Time& time){
    return (time - battery_state.header.stamp).toSec() < COMMAND_TIMEOUT;
}

bool AIRO_CONTROL_FSM::takeoff_trigered(const ros::Time& time){
    return takeoff_land_received(time) && takeoff_land_trigger.takeoff_land_trigger;
}

bool AIRO_CONTROL_FSM::land_trigered(const ros::Time& time){
    return takeoff_land_received(time) && !takeoff_land_trigger.takeoff_land_trigger;
}

double AIRO_CONTROL_FSM::twist_norm(const geometry_msgs::TwistStamped twist){
    return sqrt(twist.twist.linear.x*twist.twist.linear.x + twist.twist.linear.y*twist.twist.linear.y + twist.twist.linear.z*twist.twist.linear.z);
}

void AIRO_CONTROL_FSM::reboot(){
	// https://mavlink.io/en/messages/common.html, MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN(#246)
	mavros_msgs::CommandLong reboot;
	reboot.request.broadcast = false;
	reboot.request.command = 246; // MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN
	reboot.request.param1 = 1;	  // Reboot autopilot
	reboot.request.param2 = 0;	  // Do nothing for onboard computer
	reboot.request.confirmation = true;

	reboot_srv.call(reboot);

	ROS_INFO("FCU Rebooted!");
}

void AIRO_CONTROL_FSM::init_log(){
    // Define column headers
    std::vector<std::string> column_headers;

    if (CONTROLLER_TYPE == "unified_mpc" || CONTROLLER_TYPE == "cascaded_mpc_v2")
    {
        // Unified MPC / Cascaded MPC v2 전용 헤더 (토크 값 포함)
        column_headers = {"time", "ros_time", "fsm_state", "solve_controller", "is_landed", "is_armed", "takeoff_land_trigger", "is_waiting_for_cmd", "use_preview", "ref_x", "ref_y", "ref_z", "ref_u", "ref_v", "ref_w", "ref_ax", "ref_ay", "ref_az", "ref_phi", "ref_theta", "ref_psi", "x", "y", "z", "u", "v", "w", "ax", "ay", "az", "phi", "theta", "psi", "throttle", "torque_x", "torque_y", "torque_z", "battery_voltage"};
    }
    else
    {
        // 기존 컨트롤러 헤더
        column_headers = {"time", "ros_time", "fsm_state", "solve_controller", "is_landed", "is_armed", "takeoff_land_trigger", "is_waiting_for_cmd", "use_preview", "ref_x", "ref_y", "ref_z", "ref_u", "ref_v", "ref_w", "ref_ax", "ref_ay", "ref_az", "ref_phi", "ref_theta", "ref_psi", "x", "y", "z", "u", "v", "w", "ax", "ay", "az", "phi", "theta", "psi", "throttle", "battery_voltage"};
    }

    // Get the current time
    std::time_t now = std::time(nullptr);
    std::tm tm = *std::localtime(&now);

    // Format the time as "yyyy-mm-dd-hh-mm"
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y_%m_%d_%H_%M");
    std::string time_stamp = oss.str();

    // Get the path to the "airo_control" package
    std::string package_path = ros::package::getPath("airo_control");

    if (!package_path.empty()) {
        // Construct the full file path
        log_path = package_path + "/logs/" + time_stamp + ".csv";

        // Open the file for writing
        std::ofstream out_file(log_path);

        // Check if the file was successfully opened
        if (out_file.is_open()) {
            // Write column headers as the first row
            for (size_t i = 0; i < column_headers.size(); ++i) {
                out_file << column_headers[i];
                if (i < column_headers.size() - 1) {
                    out_file << ",";
                }
            }
            out_file << "\n";

            // Close the file
            out_file.close();
            ROS_INFO_STREAM("[AIRo Control] Data saving to " << log_path);
        } else {
            ROS_ERROR_STREAM("[AIRo Control] Failed to open the file for writing: " << log_path);
        }
    }
}

void AIRO_CONTROL_FSM::update_log(){
    Eigen::Vector3d local_euler,target_euler;
    line_to_push.clear();

    if (!log_started){
        log_started = true;
        line_to_push.push_back(0.0); // time
        log_start_time = current_time;
    }
    else{
        line_to_push.push_back((current_time - log_start_time).toSec()); // time
    }
    line_to_push.push_back(current_time.toSec());
    line_to_push.push_back(state_fsm);
    line_to_push.push_back(solve_controller);
    line_to_push.push_back(is_landed);
    line_to_push.push_back(is_armed);
    line_to_push.push_back(takeoff_land_trigger.takeoff_land_trigger);
    line_to_push.push_back(fsm_info.is_waiting_for_command);
    line_to_push.push_back(use_preview);
    if (solve_controller){
        if (!use_preview){
            line_to_push.push_back(controller_ref.ref.pose.position.x);
            line_to_push.push_back(controller_ref.ref.pose.position.y);
            line_to_push.push_back(controller_ref.ref.pose.position.z);
            line_to_push.push_back(controller_ref.ref.twist.linear.x);
            line_to_push.push_back(controller_ref.ref.twist.linear.y);
            line_to_push.push_back(controller_ref.ref.twist.linear.z);
            line_to_push.push_back(controller_ref.ref.accel.linear.x);
            line_to_push.push_back(controller_ref.ref.accel.linear.y);
            line_to_push.push_back(controller_ref.ref.accel.linear.z);
        }
        else{
            line_to_push.push_back(controller_ref_preview.ref_preview[0].pose.position.x);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].pose.position.y);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].pose.position.z);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].twist.linear.x);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].twist.linear.y);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].twist.linear.z);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].accel.linear.x);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].accel.linear.y);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].accel.linear.z);
        }
        target_euler = controller->q2rpy(attitude_target.orientation);
        line_to_push.push_back(target_euler.x());
        line_to_push.push_back(target_euler.y());
        line_to_push.push_back(target_euler.z());
    }
    else{
        for (int i = 0; i < 12; ++i) {
            line_to_push.push_back(0.0);
        }
    }
    line_to_push.push_back(local_pose.pose.position.x);
    line_to_push.push_back(local_pose.pose.position.y);
    line_to_push.push_back(local_pose.pose.position.z);
    line_to_push.push_back(local_twist.twist.linear.x);
    line_to_push.push_back(local_twist.twist.linear.y);
    line_to_push.push_back(local_twist.twist.linear.z);
    line_to_push.push_back(local_accel.accel.linear.x);
    line_to_push.push_back(local_accel.accel.linear.y);
    line_to_push.push_back(local_accel.accel.linear.z);
    local_euler = controller->q2rpy(local_pose.pose.orientation);
    line_to_push.push_back(local_euler.x());
    line_to_push.push_back(local_euler.y());
    line_to_push.push_back(local_euler.z());
    line_to_push.push_back(attitude_target.thrust);
    line_to_push.push_back(battery_state.voltage);

    std::ofstream out_file(log_path,std::ios::app);
    if (out_file.is_open()){
        for (size_t i = 0; i < line_to_push.size(); ++i){
            out_file << line_to_push[i];
            if (i < line_to_push.size() -1){
                out_file<<",";
            }
        }
        out_file << "\n";
        out_file.close();
    }
}

void AIRO_CONTROL_FSM::update_log_unified_mpc(){
    Eigen::Vector3d local_euler;
    line_to_push.clear();

    if (!log_started){
        log_started = true;
        line_to_push.push_back(0.0); // time
        log_start_time = current_time;
    }
    else{
        line_to_push.push_back((current_time - log_start_time).toSec()); // time
    }
    line_to_push.push_back(current_time.toSec());
    line_to_push.push_back(state_fsm);
    line_to_push.push_back(solve_controller);
    line_to_push.push_back(is_landed);
    line_to_push.push_back(is_armed);
    line_to_push.push_back(takeoff_land_trigger.takeoff_land_trigger);
    line_to_push.push_back(fsm_info.is_waiting_for_command);
    line_to_push.push_back(use_preview);
    
    if (solve_controller){
        // Reference 값 기록
        if (!use_preview){
            line_to_push.push_back(controller_ref.ref.pose.position.x);
            line_to_push.push_back(controller_ref.ref.pose.position.y);
            line_to_push.push_back(controller_ref.ref.pose.position.z);
            line_to_push.push_back(controller_ref.ref.twist.linear.x);
            line_to_push.push_back(controller_ref.ref.twist.linear.y);
            line_to_push.push_back(controller_ref.ref.twist.linear.z);
            line_to_push.push_back(controller_ref.ref.accel.linear.x);
            line_to_push.push_back(controller_ref.ref.accel.linear.y);
            line_to_push.push_back(controller_ref.ref.accel.linear.z);
        }
        else{
            line_to_push.push_back(controller_ref_preview.ref_preview[0].pose.position.x);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].pose.position.y);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].pose.position.z);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].twist.linear.x);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].twist.linear.y);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].twist.linear.z);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].accel.linear.x);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].accel.linear.y);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].accel.linear.z);
        }
        
        // Unified MPC는 actuator_target만 출력하므로 목표 자세는 0으로 기록
        // (또는 unified_controller 내부에서 계산한 목표 자세를 가져올 수도 있음)
        line_to_push.push_back(0.0);  // ref_phi
        line_to_push.push_back(0.0);  // ref_theta
        line_to_push.push_back(0.0);  // ref_psi
    }
    else{
        for (int i = 0; i < 12; ++i) {
            line_to_push.push_back(0.0);
        }
    }
    
    // 실제 위치, 속도, 가속도
    line_to_push.push_back(local_pose.pose.position.x);
    line_to_push.push_back(local_pose.pose.position.y);
    line_to_push.push_back(local_pose.pose.position.z);
    line_to_push.push_back(local_twist.twist.linear.x);
    line_to_push.push_back(local_twist.twist.linear.y);
    line_to_push.push_back(local_twist.twist.linear.z);
    line_to_push.push_back(local_accel.accel.linear.x);
    line_to_push.push_back(local_accel.accel.linear.y);
    line_to_push.push_back(local_accel.accel.linear.z);
    
    // 실제 자세 (unified_controller의 q2rpy 사용)
    local_euler = unified_controller->q2rpy(local_pose.pose.orientation);
    line_to_push.push_back(local_euler.x());
    line_to_push.push_back(local_euler.y());
    line_to_push.push_back(local_euler.z());
    
    // Thrust (actuator_target.controls[3]에 저장됨)
    line_to_push.push_back(actuator_target.controls[3]);
    
    // Torque (actuator_target.controls[0,1,2]에 저장됨)
    line_to_push.push_back(actuator_target.controls[0]);  // torque_x
    line_to_push.push_back(actuator_target.controls[1]);  // torque_y
    line_to_push.push_back(actuator_target.controls[2]);  // torque_z
    
    line_to_push.push_back(battery_state.voltage);

    std::ofstream out_file(log_path,std::ios::app);
    if (out_file.is_open()){
        for (size_t i = 0; i < line_to_push.size(); ++i){
            out_file << line_to_push[i];
            if (i < line_to_push.size() -1){
                out_file<<",";
            }
        }
        out_file << "\n";
        out_file.close();
    }
}

// ========================================
// 경우 3: Cascaded MPC V2 전용 로그 함수
// ========================================
void AIRO_CONTROL_FSM::update_log_cascaded_v2(){
    Eigen::Vector3d local_euler;
    Eigen::Vector3d target_euler;
    
    line_to_push.clear();

    if (!log_started){
        log_started = true;
        line_to_push.push_back(0.0); // time
        log_start_time = current_time;
    }
    else{
        line_to_push.push_back((current_time - log_start_time).toSec()); // time
    }
    line_to_push.push_back(current_time.toSec());
    line_to_push.push_back(state_fsm);
    line_to_push.push_back(solve_controller);
    line_to_push.push_back(is_landed);
    line_to_push.push_back(is_armed);
    line_to_push.push_back(takeoff_land_trigger.takeoff_land_trigger);
    line_to_push.push_back(fsm_info.is_waiting_for_command);
    line_to_push.push_back(use_preview);
    
    if (solve_controller){
        // Reference 값 기록
        if (!use_preview){
            line_to_push.push_back(controller_ref.ref.pose.position.x);
            line_to_push.push_back(controller_ref.ref.pose.position.y);
            line_to_push.push_back(controller_ref.ref.pose.position.z);
            line_to_push.push_back(controller_ref.ref.twist.linear.x);
            line_to_push.push_back(controller_ref.ref.twist.linear.y);
            line_to_push.push_back(controller_ref.ref.twist.linear.z);
            line_to_push.push_back(controller_ref.ref.accel.linear.x);
            line_to_push.push_back(controller_ref.ref.accel.linear.y);
            line_to_push.push_back(controller_ref.ref.accel.linear.z);
        }
        else{
            line_to_push.push_back(controller_ref_preview.ref_preview[0].pose.position.x);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].pose.position.y);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].pose.position.z);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].twist.linear.x);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].twist.linear.y);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].twist.linear.z);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].accel.linear.x);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].accel.linear.y);
            line_to_push.push_back(controller_ref_preview.ref_preview[0].accel.linear.z);
        }
        
        // 목표 자세 (Position XY MPC 출력)
        target_euler = position_xy_controller->q2rpy(attitude_target.orientation);
        line_to_push.push_back(target_euler.x());  // ref_phi
        line_to_push.push_back(target_euler.y());  // ref_theta
        line_to_push.push_back(target_euler.z());  // ref_psi
    }
    else{
        for (int i = 0; i < 12; ++i) {
            line_to_push.push_back(0.0);
        }
    }
    
    // 실제 위치, 속도, 가속도
    line_to_push.push_back(local_pose.pose.position.x);
    line_to_push.push_back(local_pose.pose.position.y);
    line_to_push.push_back(local_pose.pose.position.z);
    line_to_push.push_back(local_twist.twist.linear.x);
    line_to_push.push_back(local_twist.twist.linear.y);
    line_to_push.push_back(local_twist.twist.linear.z);
    line_to_push.push_back(local_accel.accel.linear.x);
    line_to_push.push_back(local_accel.accel.linear.y);
    line_to_push.push_back(local_accel.accel.linear.z);
    
    // 실제 자세
    local_euler = position_xy_controller->q2rpy(local_pose.pose.orientation);
    line_to_push.push_back(local_euler.x());
    line_to_push.push_back(local_euler.y());
    line_to_push.push_back(local_euler.z());
    
    // Thrust (actuator_target.controls[3]에 저장됨, 정규화된 값)
    line_to_push.push_back(actuator_target.controls[3]);
    
    // Torque (actuator_target.controls[0,1,2]에 저장됨)
    line_to_push.push_back(actuator_target.controls[0]);  // torque_x
    line_to_push.push_back(actuator_target.controls[1]);  // torque_y
    line_to_push.push_back(actuator_target.controls[2]);  // torque_z
    
    line_to_push.push_back(battery_state.voltage);

    std::ofstream out_file(log_path, std::ios::app);
    if (out_file.is_open()){
        for (size_t i = 0; i < line_to_push.size(); ++i){
            out_file << line_to_push[i];
            if (i < line_to_push.size() - 1){
                out_file << ",";
            }
        }
        out_file << "\n";
        out_file.close();
    }
}

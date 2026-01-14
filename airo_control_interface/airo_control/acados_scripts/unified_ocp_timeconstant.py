from acados_template import AcadosOcp, AcadosOcpSolver, AcadosModel
from casadi import SX, vertcat, sin, cos, tan
import numpy as np
import math
from scipy.linalg import block_diag

def export_unified_model() -> AcadosModel:
    """
    1차 지연 모터 동역학이 포함된 통합 드론 제어 모델 (16-State)
    
    위치 제어와 자세 제어를 하나의 MPC 문제로 통합한 16차 상태공간 모델을 반환합니다.
    이 모델은 NEU(North-East-Up) 좌표계를 사용하며, Z-Y-X 오일러 회전 순서를 따릅니다.
    
    States (16): [x, y, z, vx, vy, vz, phi, theta, psi, p, q, r, T_act, τx_act, τy_act, τz_act]
    Controls (4): [T_cmd, τx_cmd, τy_cmd, τz_cmd]
    
    Returns:
        AcadosModel: Acados OCP 솔버에서 사용할 동역학 모델 객체
    """

    model_name = 'unified_ocp'

    # --- 1. 물리 상수 정의 (Physical Constants) ---
    m = 1.5           # 질량 [kg]
    g = 9.80665       # 중력 가속도 [m/s^2]

    # 관성 모멘트 [kg*m^2]
    Ix = 0.029125     # Roll 축 관성 모멘트
    Iy = 0.029125     # Pitch 축 관성 모멘트
    Iz = 0.055225     # Yaw 축 관성 모멘트

    # ★ 핵심: 모터/액추에이터 시상수 (Time Constant) [sec]
    # 값이 작을수록 반응이 빠름
    # 일반적인 쿼드콥터 모터: 0.02s ~ 0.05s
    # 실험을 통해 측정하거나, 모터 데이터시트에서 확인
    tau_thrust = 10   # 추력 시상수 [sec]
    tau_torque = 10   # 토크 시상수 [sec] (일반적으로 추력보다 빠름)

    # --- 2. 심볼릭 변수 정의 (Symbolic Variables) ---
    
    # 2.1 기존 상태 변수 (12개)
    # ==========================================
    
    # 위치 (NEU World Frame)
    x = SX.sym('x')       # North 방향 위치 [m]
    y = SX.sym('y')       # East 방향 위치 [m]
    z = SX.sym('z')       # Up 방향 위치 (고도) [m]
    
    # 선속도 (NEU World Frame)
    vx = SX.sym('vx')     # North 방향 속도 [m/s]
    vy = SX.sym('vy')     # East 방향 속도 [m/s]
    vz = SX.sym('vz')     # Up 방향 속도 [m/s]
    
    # 자세 (Euler Angles)
    phi = SX.sym('phi')       # Roll 각 [rad]
    theta = SX.sym('theta')   # Pitch 각 [rad]
    psi = SX.sym('psi')       # Yaw 각 [rad]
    
    # 각속도 (Body Frame)
    p = SX.sym('p')       # Roll rate [rad/s]
    q = SX.sym('q')       # Pitch rate [rad/s]
    r = SX.sym('r')       # Yaw rate [rad/s]

    # 2.2 [NEW] 액추에이터 상태 변수 (4개) - 실제 작동 중인 값
    # ==========================================
    # 명령값이 아닌 실제로 모터가 출력하고 있는 값
    # 1차 지연 시스템의 출력
    T_act = SX.sym('T_act')         # 실제 추력 [N]
    tau_x_act = SX.sym('tau_x_act') # 실제 Roll 토크 [Nm]
    tau_y_act = SX.sym('tau_y_act') # 실제 Pitch 토크 [Nm]
    tau_z_act = SX.sym('tau_z_act') # 실제 Yaw 토크 [Nm]

    # 전체 상태 벡터 결합 (16×1 벡터)
    # x = [x, y, z, vx, vy, vz, φ, θ, ψ, p, q, r, T_act, τx_act, τy_act, τz_act]^T
    sym_x = vertcat(x, y, z, vx, vy, vz, phi, theta, psi, p, q, r,
                    T_act, tau_x_act, tau_y_act, tau_z_act)

    # 2.3 제어 입력 (Controls) - 명령값 (4개)
    # ==========================================
    # 이제 u는 '명령값(Command)'입니다.
    # 실제 출력은 1차 지연을 거쳐 상태 변수로 나타납니다.
    T_cmd = SX.sym('T_cmd')         # 추력 명령 [N]
    tau_x_cmd = SX.sym('tau_x_cmd') # Roll 토크 명령 [Nm]
    tau_y_cmd = SX.sym('tau_y_cmd') # Pitch 토크 명령 [Nm]
    tau_z_cmd = SX.sym('tau_z_cmd') # Yaw 토크 명령 [Nm]

    # 전체 제어 입력 벡터 결합 (4×1 벡터)
    # u = [T_cmd, τx_cmd, τy_cmd, τz_cmd]^T
    sym_u = vertcat(T_cmd, tau_x_cmd, tau_y_cmd, tau_z_cmd)

    # 2.4 상태 미분 변수 (State Derivatives) - 16개
    # ==========================================
    x_dot = SX.sym('x_dot')
    y_dot = SX.sym('y_dot')
    z_dot = SX.sym('z_dot')
    vx_dot = SX.sym('vx_dot')
    vy_dot = SX.sym('vy_dot')
    vz_dot = SX.sym('vz_dot')
    phi_dot = SX.sym('phi_dot')
    theta_dot = SX.sym('theta_dot')
    psi_dot = SX.sym('psi_dot')
    p_dot = SX.sym('p_dot')
    q_dot = SX.sym('q_dot')
    r_dot = SX.sym('r_dot')
    T_act_dot = SX.sym('T_act_dot')
    tau_x_act_dot = SX.sym('tau_x_act_dot')
    tau_y_act_dot = SX.sym('tau_y_act_dot')
    tau_z_act_dot = SX.sym('tau_z_act_dot')

    sym_xdot = vertcat(x_dot, y_dot, z_dot, vx_dot, vy_dot, vz_dot,
                       phi_dot, theta_dot, psi_dot, p_dot, q_dot, r_dot,
                       T_act_dot, tau_x_act_dot, tau_y_act_dot, tau_z_act_dot)

    # --- 3. 동역학 모델 식 (Dynamics Equations) ---
    # ============================================================

    # 3.1 위치 미분 (Kinematics) -> 속도
    dx = vx
    dy = vy
    dz = vz

    # 3.2 속도 미분 (Translational Dynamics) -> 가속도
    # ★ 중요: 명령값(T_cmd)이 아닌 실제값(T_act)을 사용!
    dvx = (T_act / m) * (cos(phi) * sin(theta) * cos(psi) + sin(phi) * sin(psi))
    dvy = (T_act / m) * (cos(phi) * sin(theta) * sin(psi) - sin(phi) * cos(psi))
    dvz = (T_act / m) * (cos(phi) * cos(theta)) - g

    # 3.3 자세 미분 (Rotational Kinematics) -> Euler Rates
    # 완전한 변환 행렬 사용 (attitude_ocp.py와 동일)
    dphi = p + q * sin(phi) * tan(theta) + r * cos(phi) * tan(theta)
    dtheta = q * cos(phi) - r * sin(phi)
    dpsi = q * sin(phi) / cos(theta) + r * cos(phi) / cos(theta)

    # 3.4 각속도 미분 (Rotational Dynamics) -> Angular Accelerations
    # ★ 중요: 명령값이 아닌 실제값(tau_x_act 등)을 사용!
    dp = (Iy - Iz) / Ix * q * r + tau_x_act / Ix
    dq = (Iz - Ix) / Iy * p * r + tau_y_act / Iy
    dr = (Ix - Iy) / Iz * p * q + tau_z_act / Iz

    # 3.5 [NEW] 액추에이터 동역학 (1차 지연 시스템)
    # ============================================================
    # 전달 함수: G(s) = 1 / (τs + 1)
    # 시간 영역: τ * ẋ + x = u  →  ẋ = (u - x) / τ
    #
    # 물리적 의미:
    # - 명령값(cmd)과 실제값(act)의 차이에 비례하여 변화
    # - τ가 작을수록 빠르게 명령을 따라감
    # - τ가 클수록 느리게 반응 (필터링 효과)
    dT_act = (T_cmd - T_act) / tau_thrust
    dtau_x_act = (tau_x_cmd - tau_x_act) / tau_torque
    dtau_y_act = (tau_y_cmd - tau_y_act) / tau_torque
    dtau_z_act = (tau_z_cmd - tau_z_act) / tau_torque

    # --- 4. 모델 생성 및 반환 ---
    # ============================================================
    
    # Explicit dynamics expression: ẋ = f(x, u)
    f_expl = vertcat(
        dx, dy, dz,                           # 위치 미분 (3)
        dvx, dvy, dvz,                        # 속도 미분 (3)
        dphi, dtheta, dpsi,                   # 자세 미분 (3)
        dp, dq, dr,                           # 각속도 미분 (3)
        dT_act, dtau_x_act, dtau_y_act, dtau_z_act  # [NEW] 액추에이터 미분 (4)
    )

    # Acados Model 객체 생성
    model = AcadosModel()
    model.f_impl_expr = sym_xdot - f_expl
    model.f_expl_expr = f_expl
    model.x = sym_x
    model.xdot = sym_xdot
    model.u = sym_u
    model.name = model_name
    
    # 비용 함수 출력 표현식 (NONLINEAR_LS)
    # 중간 스텝: y = [x(16), u(4)] = 20개
    model.cost_y_expr = vertcat(sym_x, sym_u)
    # 종단 스텝: y_e = x(16) = 16개
    model.cost_y_expr_e = sym_x
    
    model.p = []

    return model


def main():
    """
    Unified OCP 솔버 생성 메인 함수 (1차 지연 모델 포함)
    """
    
    # 1. 모델 불러오기
    ocp = AcadosOcp()
    model = export_unified_model()
    ocp.model = model

    # --- 2. 시간 및 구간 설정 ---
    Tf = 1.0  # 예측 시간 [sec]
    N = 20    # 예측 구간 수
    ocp.dims.N = N
    ocp.solver_options.tf = Tf

    # 변수 개수 (업데이트됨!)
    nx = model.x.size()[0]   # 16 (12 + 4 액추에이터 상태)
    nu = model.u.size()[0]   # 4
    ny = nx + nu             # 20
    ny_e = nx                # 16

    print(f"States (nx): {nx}")
    print(f"Controls (nu): {nu}")

    # --- 3. Cost Function 설정 ---
    ocp.cost.cost_type = 'NONLINEAR_LS'
    ocp.cost.cost_type_e = 'NONLINEAR_LS'

    # 3.1 가중치 행렬
    # 상태 가중치 (16개): [x, y, z, vx, vy, vz, φ, θ, ψ, p, q, r, T_act, τx_act, τy_act, τz_act]
    W_x = np.diag([
        # 위치 (중요도: 중간)
        100.0, 100.0, 100.0,      # x, y, z
        
        # 속도 (중요도: 낮음)
        10.0, 10.0, 10.0,         # vx, vy, vz
        
        # 자세 (중요도: 높음 - 안정성 핵심!)
        200.0, 200.0, 100.0,      # φ, θ, ψ
        
        # 각속도 (중요도: 낮음)
        10.0, 10.0, 10.0,         # p, q, r
        
        # [NEW] 액추에이터 상태 (중요도: 낮음~중간)
        # 호버링 추력(~14.7N)에 가깝게 유지하고 싶으면 가중치 높임
        # 토크는 0에 가깝게 유지
        1.0,                       # T_act (추력 실제값)
        1.0, 1.0, 1.0             # τx_act, τy_act, τz_act (토크 실제값)
    ])

    # 제어 입력 가중치 (4개): [T_cmd, τx_cmd, τy_cmd, τz_cmd]
    W_u = np.diag([
        1.0,      # T_cmd (추력 명령)
        10.0,     # τx_cmd (Roll 토크 명령)
        10.0,     # τy_cmd (Pitch 토크 명령)
        10.0      # τz_cmd (Yaw 토크 명령)
    ])

    W = block_diag(W_x, W_u)
    ocp.cost.W_e = W_x
    ocp.cost.W = W

    # Reference 초기화
    ocp.cost.yref = np.zeros(nx + nu)
    ocp.cost.yref_e = np.zeros(nx)

    # --- 4. 제약 조건 설정 ---
    
    # 4.1 제어 입력 제약 (명령값)
    u_min = np.array([0.0, -2.0, -2.0, -2.0])
    u_max = np.array([25.0, 2.0, 2.0, 2.0])
    ocp.constraints.lbu = u_min
    ocp.constraints.ubu = u_max
    ocp.constraints.idxbu = np.array([0, 1, 2, 3])

    # 4.2 상태 변수 제약
    # 인덱스: [3,4,5,6,7,8,9,10,11,12,13,14,15]
    #         vx,vy,vz,φ,θ,ψ,p,q,r,T_act,τx_act,τy_act,τz_act
    x_min = np.array([
        -10, -10, -10,                      # vx, vy, vz
        -math.pi/4, -math.pi/4, -np.pi,     # φ, θ, ψ
        -math.pi/2, -math.pi/2, -math.pi/2, # p, q, r
        0.0, -2.0, -2.0, -2.0               # [NEW] T_act, τx_act, τy_act, τz_act
    ])
    x_max = np.array([
        10, 10, 10,
        math.pi/4, math.pi/4, np.pi,
        math.pi/2, math.pi/2, math.pi/2,
        25.0, 2.0, 2.0, 2.0                 # [NEW]
    ])
    ocp.constraints.lbx = x_min
    ocp.constraints.ubx = x_max
    ocp.constraints.idxbx = np.array([3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15])

    # 4.3 초기 상태 제약
    ocp.constraints.x0 = np.zeros(nx)

    # --- 5. Solver 옵션 설정 ---
    ocp.solver_options.nlp_solver_type = 'SQP'
    ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
    ocp.solver_options.qp_solver_cond_N = 5
    ocp.solver_options.integrator_type = 'ERK'
    ocp.solver_options.tf = Tf

    # --- 6. 코드 생성 ---
    print("=" * 60)
    print("Generating Unified OCP Solver (with 1st-order Lag)...")
    print("=" * 60)
    
    ocp_solver = AcadosOcpSolver(ocp, json_file='unified_ocp.json')

    print("\n✓ Unified OCP solver generated successfully!")
    print("\n📊 Configuration Summary:")
    print(f"  States (nx):     {nx} (12 rigid body + 4 actuator)")
    print(f"  Controls (nu):   {nu}")
    print(f"  Horizon steps:   {N}")
    print(f"  Prediction time: {Tf} sec")
    print(f"  Actuator lag:    τ_thrust=0.05s, τ_torque=0.02s")
    print("=" * 60)


if __name__ == '__main__':
    main()
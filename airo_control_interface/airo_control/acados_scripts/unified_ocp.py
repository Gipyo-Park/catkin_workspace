from acados_template import AcadosOcp, AcadosOcpSolver, AcadosModel
from casadi import SX, vertcat, sin, cos, tan
import numpy as np
import math
from scipy.linalg import block_diag

def export_unified_model() -> AcadosModel:
    """
    통합 드론 제어 모델 생성 함수
    
    위치 제어와 자세 제어를 하나의 MPC 문제로 통합한 12차 상태공간 모델을 반환합니다.
    이 모델은 NEU(North-East-Up) 좌표계를 사용하며, Z-Y-X 오일러 회전 순서를 따릅니다.
    
    Returns:
        AcadosModel: Acados OCP 솔버에서 사용할 동역학 모델 객체
    """

    model_name = 'unified_ocp'

    # --- 1. 물리 상수 정의 (Physical Constants) ---
    # 실제 드론의 파라미터로 반드시 수정이 필요합니다.
    m = 20           # 질량 [kg] - 드론의 총 질량 (배터리, 센서 포함), octoH 20kg, iris 1.5kg
    g = 9.80665       # 중력 가속도 [m/s^2] - 표준 중력 상수

    # 관성 모멘트 [kg*m^2] - 드론의 회전에 대한 저항
    # 실제 드론의 CAD 모델이나 실험을 통해 측정된 값으로 교체 필요
    Ix = 7.46     # Roll 축(X축) 관성 모멘트, octoH Ix = 7.46, iris Ix = 0.029125
    Iy = 1.53     # Pitch 축(Y축) 관성 모멘트, octoH Iy = 1.53, iris Iy = 0.029125
    Iz = 8.89     # Yaw 축(Z축) 관성 모멘트, octoH Iz = 8.89, iris Iz = 0.055225

    # --- 2. 심볼릭 변수 정의 (Symbolic Variables) ---
    # CasADi의 심볼릭 변수를 사용하여 수식 기반 최적화 문제를 정의합니다.
    
    # 2.1 상태 변수 (States) - 총 12개
    # ==========================================
    
    # 위치 (NEU World Frame) - 관성 좌표계 기준
    x = SX.sym('x')       # North 방향 위치 [m]
    y = SX.sym('y')       # East 방향 위치 [m]
    z = SX.sym('z')       # Up 방향 위치 (고도) [m]
    
    # 선속도 (NEU World Frame) - 관성 좌표계 기준
    # 위치의 시간 미분값 (dx/dt, dy/dt, dz/dt)
    vx = SX.sym('vx')     # North 방향 속도 [m/s]
    vy = SX.sym('vy')     # East 방향 속도 [m/s]
    vz = SX.sym('vz')     # Up 방향 속도 (상승 속도) [m/s]
    
    # 자세 (Euler Angles: Roll, Pitch, Yaw) - Body Frame 기준
    # Z-Y-X 오일러 회전 순서 (Yaw → Pitch → Roll)
    phi = SX.sym('phi')       # Roll 각 (X축 회전) [rad] - 좌우 기울기
    theta = SX.sym('theta')   # Pitch 각 (Y축 회전) [rad] - 앞뒤 기울기
    psi = SX.sym('psi')       # Yaw 각 (Z축 회전) [rad] - 방향각
    
    # 각속도 (Body Frame) - 드론 동체 좌표계 기준
    # 자세의 시간 미분값 (오일러 각속도와는 다름!)
    p = SX.sym('p')       # Roll rate (X축 각속도) [rad/s]
    q = SX.sym('q')       # Pitch rate (Y축 각속도) [rad/s]
    r = SX.sym('r')       # Yaw rate (Z축 각속도) [rad/s]

    # 전체 상태 벡터 결합 (12×1 벡터)
    # x = [x, y, z, vx, vy, vz, φ, θ, ψ, p, q, r]^T
    sym_x = vertcat(x, y, z, vx, vy, vz, phi, theta, psi, p, q, r)

    # 2.2 제어 입력 (Controls) - 총 4개
    # ==========================================
    
    # 입력 1: 총 추력 (Thrust Force) [N]
    # 4개 모터의 총 추력, 드론을 들어올리는 힘
    # 범위: 0 ~ T_max (일반적으로 무게의 2배 이상)
    thrust = SX.sym('thrust') 
    
    # 입력 2,3,4: 토크 (Torque) [Nm]
    # 모터 속도 차이를 통해 생성되는 회전 모멘트
    tau_x = SX.sym('tau_x')   # Roll 토크 (좌우 회전 제어)
    tau_y = SX.sym('tau_y')   # Pitch 토크 (앞뒤 회전 제어)
    tau_z = SX.sym('tau_z')   # Yaw 토크 (방향 회전 제어)
    
    # 전체 제어 입력 벡터 결합 (4×1 벡터)
    # u = [T, τ_x, τ_y, τ_z]^T
    sym_u = vertcat(thrust, tau_x, tau_y, tau_z)

    # 2.3 상태 미분 변수 (State Derivatives)
    # ==========================================
    # Acados의 implicit 동역학 표현을 위해 필요 (F_impl = xdot - f(x,u) = 0)
    # Explicit 모델만 사용할 경우에도 형식상 정의 필요
    x_dot = SX.sym('x_dot')         # dx/dt
    y_dot = SX.sym('y_dot')         # dy/dt
    z_dot = SX.sym('z_dot')         # dz/dt
    vx_dot = SX.sym('vx_dot')       # dvx/dt (가속도)
    vy_dot = SX.sym('vy_dot')       # dvy/dt
    vz_dot = SX.sym('vz_dot')       # dvz/dt
    phi_dot = SX.sym('phi_dot')     # dφ/dt (오일러 각속도)
    theta_dot = SX.sym('theta_dot') # dθ/dt
    psi_dot = SX.sym('psi_dot')     # dψ/dt
    p_dot = SX.sym('p_dot')         # dp/dt (각가속도)
    q_dot = SX.sym('q_dot')         # dq/dt
    r_dot = SX.sym('r_dot')         # dr/dt

    # 상태 미분 벡터 (12×1)
    # xdot = [ẋ, ẏ, ż, v̇x, v̇y, v̇z, φ̇, θ̇, ψ̇, ṗ, q̇, ṙ]^T
    sym_xdot = vertcat(x_dot, y_dot, z_dot, vx_dot, vy_dot, vz_dot, 
                       phi_dot, theta_dot, psi_dot, p_dot, q_dot, r_dot)

    # --- 3. 동역학 모델 식 (Dynamics Equations) ---
    # NEU 좌표계 기준, Z-Y-X 오일러 회전 순서 적용된 최종 수식입니다.
    # ============================================================

    # 3.1 위치 미분 (Kinematics) -> 속도
    # ẋ = v (운동학 관계식)
    x_dot = vx      # dx/dt = vx
    y_dot = vy      # dy/dt = vy
    z_dot = vz      # dz/dt = vz

    # 3.2 속도 미분 (Translational Dynamics) -> 가속도
    # ============================================================
    # 뉴턴 제2법칙: m * a = F_total
    # a = (1/m) * (R * F_body + F_gravity)
    # 
    # F_body = [0, 0, T]^T (Body Frame에서 추력은 +Z 방향)
    # F_gravity = [0, 0, -mg]^T (NEU에서 중력은 -Z 방향)
    # R: Body → World 회전 행렬 (Z-Y-X 오일러 회전)
    #
    # 최종 수식 유도:
    # R * [0, 0, T]^T = T * [cos(φ)sin(θ)cos(ψ) + sin(φ)sin(ψ),
    #                        cos(φ)sin(θ)sin(ψ) - sin(φ)cos(ψ),
    #                        cos(φ)cos(θ)]^T
    vx_dot = (thrust / m) * (cos(phi) * sin(theta) * cos(psi) + sin(phi) * sin(psi))
    vy_dot = (thrust / m) * (cos(phi) * sin(theta) * sin(psi) - sin(phi) * cos(psi))
    vz_dot = (thrust / m) * (cos(phi) * cos(theta)) - g

    # 3.3 자세 미분 (Rotational Kinematics) -> Euler Rates
    # ============================================================
    # Body Rates (p, q, r)를 Euler Rates (φ̇, θ̇, ψ̇)로 변환
    # 변환 행렬:
    # [φ̇]   [1  sin(φ)tan(θ)  cos(φ)tan(θ)] [p]
    # [θ̇] = [0  cos(φ)        -sin(φ)     ] [q]
    # [ψ̇]   [0  sin(φ)/cos(θ)  cos(φ)/cos(θ)] [r]
    #
    # 주의: θ = ±90°에서 특이점 발생 (Gimbal Lock)
    phi_dot = p + q * sin(phi) * tan(theta) + r * cos(phi) * tan(theta)
    theta_dot = q * cos(phi) - r * sin(phi)
    psi_dot = q * sin(phi) / cos(theta) + r * cos(phi) / cos(theta)
    # phi_dot = p
    # theta_dot = q
    # psi_dot = r

    # 3.4 각속도 미분 (Rotational Dynamics) -> Angular Accelerations
    # ============================================================
    # Euler's Rotational Equation (오일러 회전 방정식):
    # J * ω̇ = τ - ω × (J * ω)
    # 
    # 전개하면:
    # Ix * ṗ = τ_x + (Iy - Iz) * q * r
    # Iy * q̇ = τ_y + (Iz - Ix) * p * r
    # Iz * ṙ = τ_z + (Ix - Iy) * p * q
    #
    # 여기서:
    # - ω × (J * ω): 자이로스코픽 효과 (Gyroscopic coupling)
    # - τ: 외부 토크 (모터에 의한 제어 토크)
    p_dot = (Iy - Iz) / Ix * q * r + tau_x / Ix
    q_dot = (Iz - Ix) / Iy * p * r + tau_y / Iy
    r_dot = (Ix - Iy) / Iz * p * q + tau_z / Iz
    # p_dot = (Iy - Iz) / Ix * theta_dot * psi_dot + tau_x / Ix
    # q_dot = (Iz - Ix) / Iy * phi_dot * psi_dot + tau_y / Iy
    # r_dot = (Ix - Iy) / Iz * phi_dot * theta_dot + tau_z / Iz


    # --- 4. 모델 생성 및 반환 ---
    # ============================================================
    
    # Explicit dynamics expression: ẋ = f(x, u)
    # 전체 상태 미분을 하나의 벡터로 결합
    f_expl = vertcat(
        x_dot, y_dot, z_dot,          # 위치 미분 (속도)
        vx_dot, vy_dot, vz_dot,       # 속도 미분 (가속도)
        phi_dot, theta_dot, psi_dot,  # 자세 미분 (오일러 각속도)
        p_dot, q_dot, r_dot           # 각속도 미분 (각가속도)
    )

    # Acados Model 객체 생성
    model = AcadosModel()

    # Implicit dynamics: F_impl = xdot - f(x,u) = 0
    # Acados 내부에서 implicit 적분기 사용 시 필요
    model.f_impl_expr = sym_xdot - f_expl
    
    # Explicit dynamics: ẋ = f(x,u)
    # ERK(Explicit Runge-Kutta) 적분기 사용 시 필요 (여기서 사용)
    model.f_expl_expr = f_expl
    
    # 상태 및 제어 변수 등록
    model.x = sym_x        # 상태 벡터
    model.xdot = sym_xdot  # 상태 미분 벡터
    model.u = sym_u        # 제어 입력 벡터
    model.name = model_name
    
    # --- NONLINEAR_LS 비용 함수를 위한 출력 표현식 정의 ---
    # ============================================================
    # NONLINEAR_LS (Nonlinear Least Squares):
    # J = Σ ||y(x,u) - y_ref||²_W
    # 
    # 중간 스텝 (k = 0, 1, ..., N-1):
    # y = [x, u] (상태 12개 + 제어 4개 = 16개)
    # 비용: ||[x - x_ref, u - u_ref]||²_W
    model.cost_y_expr = vertcat(sym_x, sym_u)
    
    # 종단 스텝 (k = N):
    # y_e = x (상태 12개만, 제어 입력 없음)
    # 비용: ||x_N - x_ref_N||²_W_e
    model.cost_y_expr_e = sym_x
    
    model.name = model_name
    
    # 파라미터가 있다면 여기에 추가 (현재는 상수로 처리하여 비워둠)
    # 예: 가변 질량, 가변 관성 모멘트 등을 런타임에 변경하려면 사용
    model.p = [] 

    return model

def main():
    """
    Unified OCP 솔버 생성 메인 함수
    
    1. 동역학 모델 로드
    2. 비용 함수 설정
    3. 제약 조건 설정
    4. 솔버 옵션 설정
    5. C 코드 생성
    """
    
    # 1. 모델 불러오기
    ocp = AcadosOcp()
    model = export_unified_model()
    ocp.model = model

    # --- 2. 시간 및 구간 설정 (Discretization) ---
    # ============================================================
    Tf = 1  # 예측 시간 (Prediction Horizon) [sec]
              # 너무 짧으면 근시안적 제어, 너무 길면 계산 부담 증가
    N = 20    # 예측 구간 수 (Number of shooting nodes)
              # 높을수록 정확하지만 계산량 증가 (일반적으로 10~50)
    ocp.dims.N = N
    ocp.solver_options.tf = Tf

    # 상태 변수 개수(nx)와 입력 변수 개수(nu)
    nx = model.x.size()[0] # 12 (x, y, z, vx, vy, vz, φ, θ, ψ, p, q, r)
    nu = model.u.size()[0] # 4 (Thrust, Torque_x, Torque_y, Torque_z)
    ny = nx + nu           # 16: 중간 구간(0~N-1)의 출력 변수 개수
    ny_e = nx              # 12: 마지막 구간(N)의 출력 변수 개수

    # --- 3. Cost Function 설정 (Weighted Least Squares) ---
    # ============================================================
    # 비용 함수 형태:
    # J = Σ_{k=0}^{N-1} ||y_k - y_ref||²_W + ||y_N - y_ref_N||²_W_e
    # 
    # 의미:
    # - 상태가 목표 궤적을 얼마나 잘 추적하는가? (추적 오차)
    # - 제어 입력이 얼마나 부드러운가? (제어 노력)
    ocp.cost.cost_type = 'NONLINEAR_LS'      # 중간 스텝 비용 타입
    ocp.cost.cost_type_e = 'NONLINEAR_LS'    # 종단 스텝 비용 타입

    # 3.1 가중치 행렬 (Weighting Matrices) - 튜닝 핵심 포인트!
    # ============================================================
    # Q_mat: 상태 변수에 대한 가중치 [x, y, z, vx, vy, vz, phi, theta, psi, p, q, r]
    # R_mat: 제어 입력에 대한 가중치 [Thrust, tau_x, tau_y, tau_z]
    
    # 튜닝 전략:
    # 1. 자세(Angle) > 위치(Pos) > 속도(Vel/Rate) 순서로 중요도 부여 권장
    # 2. 높은 가중치 = 해당 변수를 목표값에 가깝게 유지하려는 강한 의지
    # 3. 낮은 가중치 = 다른 목표 달성을 위해 희생 가능
    
    # W_x: 상태 가중치 행렬 (12×12 대각 행렬)
    W_x = np.diag([
        1.0, 1.0, 1.0,   # x, y, z (위치)
                            # z축 유지가 중요하므로 조금 더 높게
                            # 높이가 흔들리면 안정성 문제 발생
        
        1.0,  1.0,  1.0,    # vx, vy, vz (속도)
                            # 속도는 위치 추적의 부산물로 간주
                            # 너무 높으면 급격한 감속 시도 → 오버슈트
        
        100.0, 100.0, 100.0,   # phi, theta, psi (자세)
                            # 자세 유지가 가장 중요! (안전 핵심)
                            # Roll/Pitch가 커지면 추력이 수평으로 분산
                            # → 고도 유지 실패 → 추락 위험

        1,  1,  1     # p, q, r (각속도)
                            # 너무 높으면 진동 발생 (채터링)
                            # 자세 제어의 부드러움을 위해 낮게 설정
    ])

    # W_u: 제어 입력 가중치 행렬 (4×4 대각 행렬)
    # 제어 입력의 크기와 변화율에 대한 페널티
    W_u = np.diag([
        1000,    # Thrust (추력)
                # 작을수록 공격적인 제어 (빠른 응답)
                # 크면 부드러운 제어 (배터리 절약, 기계적 부담 감소)
        
        1000.0,    # Torque X (Roll 토크)
                # 토크는 모터 속도 차이로 생성
                # 너무 작으면 진동, 너무 크면 둔한 응답

        1000.0,    # Torque Y (Pitch 토크)
        1000.0     # Torque Z (Yaw 토크)
    ])

    # W 행렬 결합 (Block Diagonal)
    # ============================================================
    # 중간 스텝 가중치 (상태 12개 + 제어 4개)
    # W = diag(W_x, W_u) → 16×16 행렬
    W = block_diag(W_x, W_u)
    
    # 종단 스텝 가중치 (상태 12개만)
    # W_e = W_x → 12×12 행렬
    # Terminal Cost: 예측 마지막 시점에서 목표에 가까워야 함
    ocp.cost.W_e = W_x  # Terminal Cost (마지막 스텝은 입력 u가 없음)
    ocp.cost.W = W      # Running Cost (매 스텝마다 적용)

    # 3.2 Reference 초기화 (C++에서 업데이트됨)
    # ============================================================
    # 여기서는 형식상 0으로 초기화
    # 실제 제어 시에는 C++ 코드에서 매 스텝마다 업데이트
    
    # 중간 스텝 yref: [x, y, z, vx, vy, vz, phi, theta, psi, p, q, r, thrust, tau_x, tau_y, tau_z]
    # → 목표 위치, 속도, 자세, 각속도, 제어 입력 (16개)
    ocp.cost.yref = np.zeros(nx + nu)
    
    # 종단 스텝 yref_e: [x, y, z, vx, vy, vz, phi, theta, psi, p, q, r]
    # → 예측 마지막 시점의 목표 상태 (12개)
    ocp.cost.yref_e = np.zeros(nx)

    # --- 4. 제약 조건 설정 (Constraints) ---
    # ============================================================
    
    # 4.1 제어 입력 제약
    # ============================================================
    # 물리적 한계 및 안전 한계 반영
    # 제어 입력 범위: u_min ≤ u ≤ u_max
    
    # Thrust: 0 ~ Max (뉴턴 단위)
    # - 최소값 0: 모터가 역회전할 수 없음
    # - 최대값 T_max: 모터 최대 출력
    # 예시: T_max = 25N (약 2.5kg 들 수 있음)
    
    # Torque: -Max ~ +Max (뉴턴미터 단위)
    # - 대칭 범위: 양방향 회전 가능
    # - 최대값: 모터 속도 차이로 생성 가능한 최대 토크
    u_min = np.array([0.0,  -1.5, -1.5, -1.5])  # [T_min, τx_min, τy_min, τz_min]
    u_max = np.array([20.0,  1.5,  1.5,  1.5])  # [T_max, τx_max, τy_max, τz_max]

    ocp.constraints.lbu = u_min  # Lower Bound for u
    ocp.constraints.ubu = u_max  # Upper Bound for u
    ocp.constraints.idxbu = np.array([0, 1, 2, 3])  # 모든 입력(0~3)에 제약 적용

    # 4.2 상태 변수 제약 (각도 제한 추가)
    # ============================================================
    # 안전 운영 범위 정의
    # 상태 제약: x_min ≤ x ≤ x_max
    
    # [x, y, z, vx, vy, vz, phi, theta, psi, p, q, r]
    x_min = np.array([
        # -np.inf, -np.inf, -np.inf,      # x, y, z (무제한)
        #                                  # 위치는 작업 공간 제약이 있다면 추가 가능

        -10, -10, -10,      # vx, vy, vz (무제한)
                                         # 속도 제한이 필요하면 추가 (예: 풍속 한계)
        
        -math.pi/4, -math.pi/4, -np.pi, # phi, theta, psi
                                         # Roll/Pitch: ±45도 제한 (안전 범위)
                                         # 이 범위를 넘으면 제어 불능 위험
                                         # Yaw: 무제한 (360도 회전 가능)
        
        -math.pi/4, -math.pi/4, -math.pi/4  # p, q, r (각속도 제한)
                                             # 너무 빠른 회전 방지
                                             # 센서 측정 범위 및 안정성 고려
    ])
    
    x_max = np.array([
        # np.inf, np.inf, np.inf,
        10, 10, 10,
        math.pi/4, math.pi/4, np.pi,
        math.pi/4, math.pi/4, math.pi/4
    ])
    
    ocp.constraints.lbx = x_min  # Lower Bound for x
    ocp.constraints.ubx = x_max  # Upper Bound for x
    ocp.constraints.idxbx = np.array([3, 4, 5, 6, 7, 8, 9, 10, 11])  # 모든 상태에 적용

    # 4.3 초기 상태 제약
    # ============================================================
    # 초기 상태 (Initial State) - C++에서 매번 업데이트되지만 형식상 필요
    # x(0) = x0 (초기 조건 만족)
    ocp.constraints.x0 = np.zeros(nx)

    # --- 5. Solver 옵션 설정 (Real-Time 최적화) ---
    # ============================================================
    
    # NLP 솔버 타입 선택
    # - 'SQP': Sequential Quadratic Programming (정확도 우선)
    # - 'SQP_RTI': Real-Time Iteration (속도 우선, 1번만 반복)
    # 여기서는 attitude_ocp와 동일하게 'SQP' 사용 (수렴성 보장)
    ocp.solver_options.nlp_solver_type = 'SQP'
    
    # QP 솔버 선택
    # PARTIAL_CONDENSING_HPIPM: 중간 규모 문제에 최적
    # - 메모리 효율적
    # - 실시간 성능 우수
    ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
    
    # Condensing 파라미터
    # N개 스텝 중 5개씩 묶어서 처리 (계산 효율 향상)
    ocp.solver_options.qp_solver_cond_N = 5
    
    # 헤시안 근사 방법 (주석 처리)
    # 'GAUSS_NEWTON': 2차 미분 생략, 1차 미분만 사용
    # 생략하면 Acados가 자동으로 최적 방법 선택
    # ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
    
    # 적분기 타입
    # 'ERK': Explicit Runge-Kutta (4차 정확도, f_expl 사용)
    # 비선형 동역학에 적합, 빠른 계산
    ocp.solver_options.integrator_type = 'ERK'
    
    # 예측 시간 (위에서 정의한 Tf 재확인)
    ocp.solver_options.tf = Tf

    # --- 6. 코드 생성 ---
    # ============================================================ 
    print("=" * 60)
    print("Generating Unified OCP Solver...")
    print("=" * 60)
    
    # Acados 솔버 생성 (C 코드 자동 생성)
    # 생성 위치: ./c_generated_code/
    ocp_solver = AcadosOcpSolver(ocp, json_file='unified_ocp.json')

    print("\n✓ Unified OCP solver generated successfully!")
    print("\n📁 Generated Files:")
    print("  - c_generated_code/")
    print("  - acados_ocp_unified.json")
    print("\n📊 Configuration Summary:")
    print(f"  States (nx):     {nx}")
    print(f"  Controls (nu):   {nu}")
    print(f"  Horizon steps:   {N}")
    print(f"  Prediction time: {Tf} sec")
    print(f"  Cost type:       NONLINEAR_LS")
    print(f"  Solver:          SQP + HPIPM")
    print("=" * 60)

if __name__ == '__main__':
    main()
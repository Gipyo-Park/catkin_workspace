from acados_template import AcadosOcp, AcadosOcpSolver, AcadosModel
from casadi import SX, vertcat, sin, cos, tan
import numpy as np
import math
from scipy.linalg import block_diag

def export_attitude_altitude_model() -> AcadosModel:
    """
    자세 + 고도 통합 제어 모델
    
    핵심 아이디어: Z 가속도가 자세(φ, θ)에 직접 의존하므로
    자세와 고도를 하나의 MPC에서 제어하는 것이 물리적으로 정확함
    
    dvz = cos(φ) * cos(θ) * T/m - g
    
    State: [φ, θ, ψ, p, q, r, z, vz] (8개)
    Control: [T, τx, τy, τz] (4개)
    
    좌표계: NEU (North-East-Up)
    """
    model_name = 'attitude_altitude_ocp'

    # --- 1. 물리 상수 정의 ---
    # NOTE: 이 값들은 Acados 코드 생성에만 사용됨
    # 런타임에 다른 값을 사용하려면 파라미터로 전달해야 함
    # 현재는 고정값으로 사용 (YAML과 일치시켜야 함)
    m = 20           # 질량 [kg] - YAML: hover_thrust / g 로 계산, octoH 20kg, iris 1.5kg
    g = 9.80665       # 중력 가속도 [m/s^2]
    Ix = 7.46     # Roll 관성 모멘트 [kg*m^2] (Iris 드론 기준), octoH Ix = 7.46, iris Ix = 0.029125
    Iy = 1.53     # Pitch 관성 모멘트, octoH Iy = 1.53, iris Iy = 0.029125
    Iz = 8.89     # Yaw 관성 모멘트, octoH Iz = 8.89, iris Iz = 0.055225

    # --- 2. 심볼릭 변수 정의 ---
    # 상태 변수 (8개)
    phi = SX.sym('phi')       # Roll 각 [rad]
    theta = SX.sym('theta')   # Pitch 각 [rad]
    psi = SX.sym('psi')       # Yaw 각 [rad]
    p = SX.sym('p')           # Roll rate [rad/s]
    q = SX.sym('q')           # Pitch rate [rad/s]
    r = SX.sym('r')           # Yaw rate [rad/s]
    z = SX.sym('z')           # 고도 (Up) [m]
    vz = SX.sym('vz')         # 상승 속도 [m/s]
    sym_x = vertcat(phi, theta, psi, p, q, r, z, vz)

    # 제어 입력 (4개)
    thrust = SX.sym('thrust')   # 총 추력 [N]
    tau_x = SX.sym('tau_x')     # Roll 토크 [Nm]
    tau_y = SX.sym('tau_y')     # Pitch 토크 [Nm]
    tau_z = SX.sym('tau_z')     # Yaw 토크 [Nm]
    sym_u = vertcat(thrust, tau_x, tau_y, tau_z)

    # 상태 미분 변수
    phi_dot = SX.sym('phi_dot')
    theta_dot = SX.sym('theta_dot')
    psi_dot = SX.sym('psi_dot')
    p_dot = SX.sym('p_dot')
    q_dot = SX.sym('q_dot')
    r_dot = SX.sym('r_dot')
    z_dot = SX.sym('z_dot')
    vz_dot = SX.sym('vz_dot')
    sym_xdot = vertcat(phi_dot, theta_dot, psi_dot, p_dot, q_dot, r_dot, z_dot, vz_dot)

    # --- 3. 동역학 모델 정의 ---
    # 자세 운동학 (Kinematics) - Body Frame → Euler rates
    dphi = p + q * sin(phi) * tan(theta) + r * cos(phi) * tan(theta)
    dtheta = q * cos(phi) - r * sin(phi)
    dpsi = q * sin(phi) / cos(theta) + r * cos(phi) / cos(theta)

    # 자세 동역학 (Dynamics) - Euler's equation
    dp = (Iy - Iz) / Ix * q * r + tau_x / Ix
    dq = (Iz - Ix) / Iy * p * r + tau_y / Iy
    dr = (Ix - Iy) / Iz * p * q + tau_z / Iz

    # 고도 동역학 (핵심: 자세와 커플링!)
    # NEU 좌표계: Z가 위쪽이므로 cos(φ)cos(θ)T/m - g
    dz = vz
    dvz = cos(phi) * cos(theta) * thrust / m - g

    # 전체 동역학
    f_expl = vertcat(dphi, dtheta, dpsi, dp, dq, dr, dz, dvz)
    f_impl = sym_xdot - f_expl

    # --- 4. Acados 모델 구성 ---
    model = AcadosModel()
    model.f_impl_expr = f_impl
    model.f_expl_expr = f_expl
    model.x = sym_x
    model.xdot = sym_xdot
    model.u = sym_u
    model.cost_y_expr = vertcat(sym_x, sym_u)  # 중간 비용: 상태 + 제어
    model.cost_y_expr_e = sym_x                 # 종단 비용: 상태만
    model.name = model_name

    return model


def main():
    ocp = AcadosOcp()
    model = export_attitude_altitude_model()
    ocp.model = model

    # --- 차원 정의 ---
    nx = 8   # [φ, θ, ψ, p, q, r, z, vz]
    nu = 4   # [T, τx, τy, τz]
    ny = nx + nu   # 12
    ny_e = nx      # 8

    # --- 예측 구간 설정 ---
    # 자세 동역학이 빠르므로 더 짧은 예측 구간 사용
    Tf = 1   # 예측 시간 [s] (attitude_ocp의 1.0s보다 짧게)
    N = 20     # 예측 스텝 수
    ocp.dims.N = N

    # --- 비용 함수 설정 ---
    ocp.cost.cost_type = 'NONLINEAR_LS'
    ocp.cost.cost_type_e = 'NONLINEAR_LS'

    # 상태 가중치 Q: [φ, θ, ψ, p, q, r, z, vz]
    W_x = np.diag([
        100.0,   # φ (Roll) - 자세 안정성 중요
        100.0,   # θ (Pitch)
        50.0,    # ψ (Yaw)
        1.0,     # p (Roll rate)
        1.0,     # q (Pitch rate)
        1.0,     # r (Yaw rate)
        200.0,   # z (고도) - 고도 유지 매우 중요
        10.0     # vz (상승 속도)
    ])

    # 제어 가중치 R: [T, τx, τy, τz]
    W_u = np.diag([
        10.0,    # Thrust - 너무 크면 응답 느려짐
        100.0,   # τx (Roll 토크)
        100.0,   # τy (Pitch 토크)
        100.0    # τz (Yaw 토크)
    ])

    # 통합 가중치 W = diag(Q, R)
    W = block_diag(W_x, W_u)

    ocp.cost.W = W
    ocp.cost.W_e = W_x
    ocp.cost.yref = np.zeros(ny)
    ocp.cost.yref_e = np.zeros(ny_e)

    # --- 제약 조건 설정 ---
    # 물리적 한계값 정의
    T_min = 0.0          # 최소 추력 [N]
    T_max = 25.0         # 최대 추력 [N] (약 1.7g)
    tau_max = 2.0        # 최대 토크 [Nm]
    phi_max = math.pi / 4    # ±45°
    theta_max = math.pi / 4  # ±45°

    # 제어 입력 제약: [T, τx, τy, τz]
    ocp.constraints.lbu = np.array([T_min, -tau_max, -tau_max, -tau_max])
    ocp.constraints.ubu = np.array([T_max, tau_max, tau_max, tau_max])
    ocp.constraints.idxbu = np.array([0, 1, 2, 3])

    # 상태 제약: φ, θ만 제한 (안전을 위해)
    ocp.constraints.lbx = np.array([-phi_max, -theta_max])
    ocp.constraints.ubx = np.array([phi_max, theta_max])
    ocp.constraints.idxbx = np.array([0, 1])  # φ, θ 인덱스

    # 초기 상태
    ocp.constraints.x0 = np.zeros(nx)

    # --- 솔버 옵션 설정 ---
    ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
    ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
    ocp.solver_options.integrator_type = 'ERK'
    ocp.solver_options.sim_method_num_stages = 4  # RK4
    ocp.solver_options.sim_method_num_steps = 2   # 더 정확한 적분
    ocp.solver_options.nlp_solver_type = 'SQP'
    ocp.solver_options.qp_solver_cond_N = 5
    ocp.solver_options.tf = Tf

    # 솔버 생성
    ocp_solver = AcadosOcpSolver(ocp, json_file='attitude_altitude_ocp.json')
    
    print("=" * 60)
    print("Attitude + Altitude MPC Solver Generated Successfully!")
    print(f"  States (nx):     {nx} [φ, θ, ψ, p, q, r, z, vz]")
    print(f"  Controls (nu):   {nu} [T, τx, τy, τz]")
    print(f"  Horizon (Tf):    {Tf}s, N={N} steps")
    print(f"  Thrust range:    [{T_min}, {T_max}] N")
    print(f"  Torque range:    ±{tau_max} Nm")
    print(f"  Attitude limit:  ±{math.degrees(phi_max)}°")
    print("=" * 60)

    return ocp_solver


if __name__ == '__main__':
    main()
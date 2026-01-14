from acados_template import AcadosOcp, AcadosOcpSolver, AcadosModel
from casadi import SX, vertcat, sin, cos
import numpy as np
import math
from scipy.linalg import block_diag

def export_position_xy_model() -> AcadosModel:
    """
    XY 평면 위치 제어 모델
    기존 quadrotor_model.py에서 z, vz 제거
    T ≈ mg 가정 (hover 근처)
    
    State: [x, y, vx, vy, φ, θ] (6개)
    Control: [φ_cmd, θ_cmd] (2개)
    Parameter: [τ_φ, τ_θ, ψ] (3개)
    """
    model_name = 'position_xy_ocp'
    
    # 물리 상수
    g = 9.80665
    
    # States (6개)
    x = SX.sym('x')           # North 위치 [m]
    y = SX.sym('y')           # East 위치 [m]
    vx = SX.sym('vx')         # North 속도 [m/s]
    vy = SX.sym('vy')         # East 속도 [m/s]
    phi = SX.sym('phi')       # Roll 각 [rad]
    theta = SX.sym('theta')   # Pitch 각 [rad]
    sym_x = vertcat(x, y, vx, vy, phi, theta)
    
    # Controls (2개)
    phi_cmd = SX.sym('phi_cmd')     # Roll 명령 [rad]
    theta_cmd = SX.sym('theta_cmd') # Pitch 명령 [rad]
    sym_u = vertcat(phi_cmd, theta_cmd)
    
    # Parameters (3개)
    tau_phi = SX.sym('tau_phi')     # Roll 시정수
    tau_theta = SX.sym('tau_theta') # Pitch 시정수
    psi = SX.sym('psi')             # 현재 Yaw (측정값)
    sym_p = vertcat(tau_phi, tau_theta, psi)
    
    # State derivatives
    x_dot = SX.sym('x_dot')
    y_dot = SX.sym('y_dot')
    vx_dot = SX.sym('vx_dot')
    vy_dot = SX.sym('vy_dot')
    phi_dot = SX.sym('phi_dot')
    theta_dot = SX.sym('theta_dot')
    sym_xdot = vertcat(x_dot, y_dot, vx_dot, vy_dot, phi_dot, theta_dot)
    
    # Dynamics (T/m ≈ g 가정, NEU 좌표계)
    dx = vx
    dy = vy
    dvx = (cos(phi)*sin(theta)*cos(psi) + sin(phi)*sin(psi)) * g
    dvy = (cos(phi)*sin(theta)*sin(psi) - sin(phi)*cos(psi)) * g
    dphi = (phi_cmd - phi) / tau_phi
    dtheta = (theta_cmd - theta) / tau_theta
    
    f_expl = vertcat(dx, dy, dvx, dvy, dphi, dtheta)
    f_impl = sym_xdot - f_expl
    
    # Acados Model 구성
    model = AcadosModel()
    model.f_impl_expr = f_impl
    model.f_expl_expr = f_expl
    model.x = sym_x
    model.xdot = sym_xdot
    model.u = sym_u
    model.p = sym_p
    model.cost_y_expr = vertcat(sym_x, sym_u)  # 중간 비용: 상태 + 제어
    model.cost_y_expr_e = sym_x                 # 종단 비용: 상태만
    model.name = model_name
    
    return model


def main():
    ocp = AcadosOcp()
    model = export_position_xy_model()
    ocp.model = model
    
    # 차원 정의
    nx = 6   # [x, y, vx, vy, φ, θ]
    nu = 2   # [φ_cmd, θ_cmd]
    nparam = 3  # [τ_φ, τ_θ, ψ]
    ny = nx + nu   # 8
    ny_e = nx      # 6
    
    # 예측 구간 설정
    Tf = 1.0   # 예측 시간 [s]
    N = 20     # 예측 스텝 수
    ocp.dims.N = N
    
    # 파라미터 초기값
    ocp.parameter_values = np.zeros(nparam)
    
    # ========== 비용 함수 설정 ==========
    ocp.cost.cost_type = 'NONLINEAR_LS'
    ocp.cost.cost_type_e = 'NONLINEAR_LS'
    
    # 상태 가중치 Q: [x, y, vx, vy, φ, θ]
    W_x = np.diag([80.0, 80.0, 20.0, 20.0, 5.0, 5.0])
    
    # 제어 가중치 R: [φ_cmd, θ_cmd]
    # 너무 크면 응답이 느려지므로 적절히 조절
    W_u = np.diag([500.0, 500.0])
    
    # 통합 가중치 W = diag(Q, R)
    W = block_diag(W_x, W_u)
    
    ocp.cost.W = W  # 러닝 코스트에 사용될 가중치, 상태와 제어입력을 합친 벡터
    ocp.cost.W_e = W_x  # 터미널 코스트에 사용될 가중치, 상태 벡터
    ocp.cost.yref = np.zeros(ny)
    ocp.cost.yref_e = np.zeros(ny_e)
    
    # ========== 제약 조건 설정 ==========
    # 제어 입력 제약: |φ_cmd|, |θ_cmd| ≤ 45°
    phi_max = math.pi / 4
    theta_max = math.pi / 4
    
    ocp.constraints.lbu = np.array([-phi_max, -theta_max])
    ocp.constraints.ubu = np.array([phi_max, theta_max])
    ocp.constraints.idxbu = np.array([0, 1])
    
    # 상태 제약: |φ|, |θ| ≤ 45°
    ocp.constraints.lbx = np.array([-phi_max, -theta_max])
    ocp.constraints.ubx = np.array([phi_max, theta_max])
    ocp.constraints.idxbx = np.array([4, 5])  # φ, θ 인덱스
    
    # 초기 조건
    ocp.constraints.x0 = np.zeros(nx)
    
    # ========== 솔버 옵션 ==========
    ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
    # ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
    ocp.solver_options.integrator_type = 'ERK'
    # ocp.solver_options.sim_method_num_stages = 4
    # ocp.solver_options.sim_method_num_steps = 1
    ocp.solver_options.nlp_solver_type = 'SQP'
    ocp.solver_options.qp_solver_cond_N = 5
    ocp.solver_options.tf = Tf
    
    # 솔버 생성
    ocp_solver = AcadosOcpSolver(ocp, json_file='position_xy_ocp.json')
    print("=" * 60)
    print("Position XY MPC Solver Generated Successfully!")
    print(f"  States (nx):     {nx}")
    print(f"  Controls (nu):   {nu}")
    print(f"  Parameters (np): {nparam}")
    print(f"  Horizon (Tf):    {Tf}s, N={N} steps")
    print("=" * 60)
    
    return ocp_solver


if __name__ == '__main__':
    main()
from acados_template import AcadosOcp, AcadosOcpSolver, AcadosModel
from casadi import SX, vertcat, sin, cos, tan
import numpy as np
import math
from scipy.linalg import block_diag

def export_attitude_model() -> AcadosModel:
    model_name = 'attitude_ocp'

    # NED 데이터를 넣으면 NED 모델이 되고,
    # NEU 데이터를 넣으면 NEU 모델이 됩니다.

    # --- 1. 물리 상수 정의 ---
    Ix = 7.46   # octoH Ix = 7.46, iris Ix = 0.029125
    Iy = 1.53   # octoH Iy = 1.53, iris Iy = 0.029125
    Iz = 8.89   # octoH Iz = 8.89, iris Iz = 0.055225

    # --- 2. 심볼릭 변수 정의 ---
    # 상태 (States)
    phi = SX.sym('phi')        # Roll angle
    theta = SX.sym('theta')    # Pitch angle
    psi = SX.sym('psi')        # Yaw angle
    p = SX.sym('p')            # Roll rate
    q = SX.sym('q')            # Pitch rate
    r = SX.sym('r')            # Yaw rate
    sym_x = vertcat(phi, theta, psi, p, q, r)

    # 제어 입력 (Controls)
    tau_x = SX.sym('tau_x')      # Roll torque
    tau_y = SX.sym('tau_y')      # Pitch torque
    tau_z = SX.sym('tau_z')      # Yaw torque
    sym_u = vertcat(tau_x, tau_y, tau_z)

    # 상태의 시간 미분
    phi_dot = SX.sym('phi_dot')
    theta_dot = SX.sym('theta_dot')
    psi_dot = SX.sym('psi_dot')
    p_dot = SX.sym('p_dot')
    q_dot = SX.sym('q_dot')
    r_dot = SX.sym('r_dot')
    sym_xdot = vertcat(phi_dot, theta_dot, psi_dot, p_dot, q_dot, r_dot)

    # --- 3. 동역학 및 운동학 모델 정의 ---
    # 운동학 (Kinematics) Body Frame 
    dphi = p + q * sin(phi) * tan(theta) + r * cos(phi) * tan(theta)
    dtheta = q * cos(phi) - r * sin(phi)
    dpsi = q * sin(phi) / cos(theta) + r * cos(phi) / cos(theta)

    # 동역학 (Dynamics)기반 Global Frame 
    dp = (Iy - Iz) / Ix * q * r + tau_x / Ix
    dq = (Iz - Ix) / Iy * p * r + tau_y / Iy
    dr = (Ix - Iy) / Iz * p * q + tau_z / Iz
    
    # Explicit 형태의 전체 모델
    f_expl = vertcat(dphi, dtheta, dpsi, dp, dq, dr)
    
    # Implicit 형태
    f_impl = sym_xdot - f_expl

    # --- 4. Acados 모델 구성 ---
    model = AcadosModel()
    model.f_impl_expr = f_impl
    model.f_expl_expr = f_expl
    model.x = sym_x
    model.xdot = sym_xdot
    model.u = sym_u
    # 비용 함수를 위한 출력 y 정의
    model.cost_y_expr = vertcat(sym_x, sym_u) # 중간 비용: 상태와 제어 모두
    model.cost_y_expr_e = sym_x             # 종단 비용: 상태만
    model.name = model_name



    return model

def main():
    ocp = AcadosOcp()

    # 모델 설정
    model = export_attitude_model()
    ocp.model = model
    
    # --- 파라미터 설정 ---
    Tf = 1.0  # 예측 시간
    N = 20    # 예측 스텝
    ocp.dims.N = N

    # --- 비용 함수 설정 ---
    # 비용 함수: J = Σ ||x-xref||²_Q + ||u||²_R + ||xN-xref_N||²_P
    nx = model.x.size()[0]
    nu = model.u.size()[0]
    

    # set cost
    W_x = np.diag([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])    #Q_mat # phi, theta, psi, p, q, r
    W_u = np.diag([1, 1, 1])                  #R_mat # tau_x, tau_y, tau_z
    W = block_diag(W_x, W_u)
    ocp.cost.W_e = W_x  # 터미널 코스트에 사용될 가중치, 상태 벡터
    ocp.cost.W = W  # 러닝 코스트에 사용될 가중치, 상태와 제어입력을 합친 벡터
    
    ocp.cost.cost_type = 'NONLINEAR_LS'
    ocp.cost.cost_type_e = 'NONLINEAR_LS'

    # y_ref 초기화 (실제 값은 C++에서 매번 업데이트)
    # 중간 스텝 yref[0~N-1]: [phi, theta, psi, p, q, r, τx, τy, τz]
    # 종단 스텝 yref_e[N]: [phi, theta, psi, p, q, r]
    ocp.cost.yref = np.zeros(nx + nu)
    ocp.cost.yref_e = np.zeros(nx)


    # --- 제약 조건 설정 ---
    # 제약 조건: 동역학, 토크 한계, 각도 한계
    
    # 제약 조건 값 정의
    u_min = np.array([-math.pi/4, -math.pi/4, -math.pi/4]) # tau_x, tau_y, tau_z
    u_max = np.array([math.pi/4, math.pi/4, math.pi/4])
    x_min = np.array([-math.pi/4,-math.pi/4,-math.pi,-math.pi/4,-math.pi/4,-math.pi/4]) # phi, theta, psi, p, q, r
    x_max = np.array([math.pi/4,math.pi/4,math.pi,math.pi/4,math.pi/4,math.pi/4])

    # 제어 입력 제약 (토크)
    ocp.constraints.lbu = u_min
    ocp.constraints.ubu = u_max
    ocp.constraints.idxbu = np.array([0, 1, 2]) # 제어 입력 [tau_x, tau_y, tau_z] 전부에 대해 제약 적용

    # 상태 변수 제약 (각도 및 각속도)
    ocp.constraints.lbx = x_min
    ocp.constraints.ubx = x_max
    ocp.constraints.idxbx = np.array([0, 1, 2, 3, 4, 5]) # 상태 [phi, theta, psi, p, q, r] 전부에 대해 제약 적용

    # 초기 상태 x0 초기화
    ocp.constraints.x0 = np.zeros(nx)

    # --- 솔버 옵션 설정 ---
    ocp.solver_options.nlp_solver_type = 'SQP'
    ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
    ocp.solver_options.qp_solver_cond_N = 5
    # ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
    ocp.solver_options.integrator_type = 'ERK'
    ocp.solver_options.tf = Tf

    # 솔버 생성
    ocp_solver = AcadosOcpSolver(ocp, json_file='attitude_ocp.json')
    print("Attitude OCP solver generated successfully.")

if __name__ == '__main__':
    main()
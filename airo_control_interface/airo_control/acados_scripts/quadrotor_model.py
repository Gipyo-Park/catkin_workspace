from acados_template import AcadosOcp, AcadosOcpSolver, AcadosModel
from casadi import SX, vertcat, sin, cos
import numpy as np
import math
from scipy.linalg import block_diag

def export_quadrotor_model() -> AcadosModel:

    model_name = 'quadrotor'

    # constent parameters
    g = 9.80665                       # gravity constant [m/s^2]
    
    # states
    x = SX.sym('x')                 # earth position x
    y = SX.sym('y')                 # earth position y
    z = SX.sym('z')                 # earth position z
    u = SX.sym('u')                 # earth velocity x, x\dot
    v = SX.sym('v')                 # earth velocity y, y\dot
    w = SX.sym('w')                 # earth velocity z, z\dot
    phi = SX.sym('phi')             # roll angle phi
    theta = SX.sym('theta')         # pitch angle
    sym_x = vertcat(x,y,z,u,v,w,phi,theta)  # state 설정
    
    # controls
    a_z = SX.sym('a_z')             # thrust command
    phi_cmd = SX.sym('phi_cmd')     # roll angle command
    theta_cmd = SX.sym('theta_cmd') # pitch angle command
    sym_u = vertcat(a_z,phi_cmd,theta_cmd)  # control input 설정

    # parameters
    tau_phi = SX.sym('tau_phi')     # time constant, mpc.cpp에서 YAML 파일 값을 읽어와 매번 업데이트
    tau_theta = SX.sym('tau_theta') # time constant, mpc.cpp에서 YAML 파일 값을 읽어와 매번 업데이트
    psi = SX.sym('psi')             # yaw angle
    sym_p = vertcat(tau_phi,tau_theta,psi)  # 드론의 롤/피치 자세 제어 응답 속도를 나타내는 시정수(time constant)입니다. mpc_gazebo.yaml 파일값

    # xdot for f_impl
    x_dot = SX.sym('x_dot')
    y_dot = SX.sym('y_dot')
    z_dot = SX.sym('z_dot')
    u_dot = SX.sym('u_dot')
    v_dot = SX.sym('v_dot')
    w_dot = SX.sym('w_dot')
    phi_dot = SX.sym('phi_dot')
    theta_dot = SX.sym('theta_dot')
    sym_xdot = vertcat(x_dot,y_dot,z_dot,u_dot,v_dot,w_dot,phi_dot,theta_dot)   # state_dot 설정

    # dynamics
    dx = u
    dy = v
    dz = w
    du = (cos(phi)*sin(theta)*cos(psi) + sin(phi)*sin(psi)) * a_z   # 왜 1/m 이 없지? , Global Frame 동역학
    dv = (cos(phi)*sin(theta)*sin(psi) - sin(phi)*cos(psi)) * a_z   # 왜 1/m 이 없지? , Global Frame 동역학
    dw = -g + cos(theta) * cos(phi) * a_z   # 왜 1/m 이 없지? , Global Frame 동역학 , NEU 좌표계를 써서 얻은 모델
    dphi = (phi_cmd - phi) / tau_phi    # (목표각도 - 현재각도) / 시정수 , 실제로는 비선형식이 있지만, 복잡해서 지연이 있다는 현실만 가지고 모델링한 식
    dtheta = (theta_cmd - theta) / tau_theta    # (목표각도 - 현재각도) / 시정수  , 실제로는 비선형식이 있지만, 복잡해서 지연이 있다는 현실만 가지고 모델링한 식
    f_expl = vertcat(dx,dy,dz,du,dv,dw,dphi,dtheta) # Explicit function

    f_impl = sym_xdot - f_expl  # Implicit function
    # f_impl 은 ẋ - f(x, u) = 0 이라는 Implicit 형태의 방정식을 정의한 것입니다, 단지 Acados 프레임워크가 요구하는 형태로 맞춰준 것뿐

    # nonlinear least sqares
    # cost_y_expr 는 러닝 코스트 : Expression의 약자, 이 단어가 붙어있으면, 해당 변수는 숫자 값이 아니라 기호(symbol)로 이루어진 수학적인 '수식' 그 자체를 담고 있다는 의미
    # cost_y_expr_e 터미널 코스트 : End 의 약자, 터미널 코스트에는 최종 목적지에 잘 도달했는지를 평가하기 위해 '상태 오차'만을 포함시키는 경우가 많습니다
    # y는 상태와 제어입력을 합친 벡터
    cost_y_expr = vertcat(sym_x, sym_u)
    #W = block_diag(W_x, W_u)
    
    model = AcadosModel()
    model.f_impl_expr = f_impl
    model.f_expl_expr = f_expl
    model.x = sym_x
    model.xdot = sym_xdot
    model.u = sym_u
    model.p = sym_p
    model.cost_y_expr = cost_y_expr     # 중간 단계에서는 상태(x)와 제어(u) 모두 고려
    model.cost_y_expr_e = sym_x         # 마지막 단계에서는 최종 상태(x)만 고려
    model.name = model_name
    
    return model

def main():
    # create ocp object to formulate the OCP
    ocp = AcadosOcp()   # MPC가 풀어야 할 전체 문제, 즉 비어있는 객체를 만든다

    # set model
    model = export_quadrotor_model()
    ocp.model = model   # 이 OCP는 이 모델을 기반으로 풀어야 해
    nx = model.x.size()[0]
    nu = model.u.size()[0]
    nparam = model.p.size()[0]

    # Set prediction size
    Tf = 1.0    # Prediction horizon (seconds), 1초의 미래를 보겠다 
    N = 20      # Prediction steps, Tf초의 미래를 N 만큼 나눠서 보겠다, 
    ocp.dims.N = N

    # set parameters
    # 파라미터 벡터의 값을 담는 공간
    ocp.parameter_values = np.zeros((nparam, ))

    # set cost
    W_x = np.diag([60, 60, 60, 30, 30, 30, 10, 10])    #Q_mat, Weight x, xyz uvw phitheta
    W_u = np.diag([100, 2000, 2000])                  #R_mat, Weight u, a_z phi_cmd theta_cmd
    W = block_diag(W_x, W_u)
    ocp.cost.W_e = W_x  # 터미널 코스트에 사용될 가중치, 상태 벡터
    ocp.cost.W = W  # 러닝 코스트에 사용될 가중치, 상태와 제어입력을 합친 벡터

    # LINEAR_LS 비용 함수는 || Vx*x + Vu*u - V_ref ||² 와 같은 형태를 했던 흔적
    # V_x = np.diag([1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
    # V_xe = np.diag([1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
    # V_u = np.diag([1.0, 1.0, 1.0])
    # ocp.cost.Vx = V_x
    # ocp.cost.Vx_e = V_xe
    # ocp.cost.Vu = V_u

    # the 'EXTERNAL' cost type can be used to define general cost terms
    # NOTE: This leads to additional (exact) hessian contributions when using GAUSS_NEWTON hessian.
    # ocp.model.con_h_expr 로 constraint 도 맘대로 설정가능할수도?
    #ocp.cost.cost_type = 'EXTERNAL'        # 사용자는 || y - y_ref ||² 라는 정해진 틀을 벗어나 원하는 형태의 어떤 복잡한 비용 함수라도 CasADi 수식으로 직접 만들어서 제공할 수 있습니다
    #ocp.cost.cost_type_e = 'EXTERNAL'
    ocp.cost.cost_type = 'NONLINEAR_LS'     # 비선형 최소제곱(Nonlinear Least Squares) 형태의 비용 함수, Acados가 알아서 || y - y_ref ||² 형태의 비용 함수를 구성
    # 비용 함수를 '비선형 최소제곱(Nonlinear Least Squares)' 형태로 사용하겠다는 의미, 
    # 이 비용은 (y - y_ref)^T * W * (y - y_ref) 형태로 계산됩니다. y는 상태와 제어입력을 합친 벡터, y_ref는 우리가 원하는 목표값, W는 가중치 행렬
    ocp.cost.cost_type_e = 'NONLINEAR_LS'

    # set constraints
    # ocp.cost.cost_type = 'EXTERNAL'로 설정하고, CasADi를 이용해 완전히 새로운 형태의 비용 함수를 직접 정의할 수 있습니다.
    # 1. 제약 조건 값 정의
    u_min = np.array([0, -math.pi/4, -math.pi/4])
    u_max = np.array([20, math.pi/4, math.pi/4])
    x_min = np.array([-math.pi/4,-math.pi/4])
    x_max = np.array([math.pi/4,math.pi/4])

    # 2. 제어(u)에 대한 상한/하한 설정
    # a_z, phi_cmd, theta_cmd 에 대한 상한/하한 설정
    ocp.constraints.lbu = u_min
    ocp.constraints.ubu = u_max
    ocp.constraints.idxbu = np.array([0,1,2])

    # 3. 상태(x)에 대한 상한/하한 설정
    # x,y,z,u,v,w,phi,theta 에 대한 상한/하한 설정
    ocp.constraints.lbx = x_min
    ocp.constraints.ubx = x_max
    ocp.constraints.idxbx = np.array([6,7]) # 상태 [x,y,z,u,v,w,phi,theta] 중에서 어떤 인덱스에 이 상/하한을 적용할지 지정
    ocp.constraints.x0 = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    # reference trajectory (will be overwritten later)
    # main 함수에서는 0으로 초기화만 해두고, 실제 비행 시에는 mpc.cpp에서 매 순간 새로운 목표 궤적을 이 변수에 채워 넣습니다
    x_ref = np.zeros(nx)
    ocp.cost.yref = np.concatenate((x_ref, np.array([0.0, 0.0, 0.0])))
    ocp.cost.yref_e = x_ref

    # set options
    # QP 문제를 어떻게 구성해서 해결사에게 전달할지에 대한 '전처리' 방식입니다. 
    # FULL_CONDENSING은 전체 예측 구간(N=20)을 하나의 크고 빽빽한 문제로 압축하는 방식이고, 
    # PARTIAL_CONDENSING은 몇 개의 구간(qp_solver_cond_N = 5에서 5개로 설정)씩 묶어서 중간 크기의 문제들로 만드는 방식
    ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM' # FULL_CONDENSING_QPOASES
    # PARTIAL_CONDENSING_HPIPM, FULL_CONDENSING_QPOASES, FULL_CONDENSING_HPIPM,
    # PARTIAL_CONDENSING_QPDUNES, PARTIAL_CONDENSING_OSQP, FULL_CONDENSING_DAQP
    #ocp.solver_options.hessian_approx = 'GAUSS_NEWTON' # 'GAUSS_NEWTON', 'EXACT'
    ocp.solver_options.integrator_type = 'ERK'      # Explicit Runge-Kutta
    ocp.solver_options.qp_solver_cond_N = 5
    #ocp.solver_options.print_level = 0
    ocp.solver_options.nlp_solver_type = 'SQP' # SQP_RTI, SQP

    # set prediction horizon
    ocp.solver_options.tf = Tf
    ocp_solver = AcadosOcpSolver(ocp, json_file = 'acados_ocp.json')

    # simX = np.ndarray((N+1, nx))
    # simU = np.ndarray((N, nu))

    # status = ocp_solver.solve()
    # ocp_solver.print_statistics() # encapsulates: stat = ocp_solver.get_stats("statistics")

    # if status != 0:
    #     raise Exception(f'acados returned status {status}.')

if __name__ == '__main__':
    main()
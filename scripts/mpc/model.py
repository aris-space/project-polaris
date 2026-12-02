import casadi as ca
import numpy as np

"""
 Parameter values for the EoM, currently taking the ones from the sim

"""

m, Iz = 32.41, 11.48  # dry mass and rotational inertia in z
m_u = m + 0.67  # surge mass incl. added mass
m_v = m + 4.86  # sway mass incl. added mass
I_r = Iz + 1.5  # yaw inertia incl. added mass
d_lin = [17.0, 96.5, 85.9]  # linear drag: surge, sway, yaw
d_quad = [34.1, 193.1, 85.9]  # quadratic drag: surge, sway, yaw


"""
Building of the relevant symbolic variables. Only those that are actually inputs of the function are declared. The rest can be build from them
"""
x = ca.SX.sym("x", 6)  # full state vector [x,y,yaw, u, v, r]
tau = ca.SX.sym("tau", 3)  # generalized forces [X, Y, N]

psi = x[2]
nu = x[3:6]  # [u, v, r] as a 3-vector, for the matrix equation
u, v, r = x[3], x[4], x[5]  # individually, for building C and D

M = ca.DM(np.diag([m_u, m_v, I_r]))
print(M)


"""
horzcat stacks entries horizontally, while vertcat stacks all three rows vertically into a 3x3 at the end. ca.diag makes a diagonal matrix out of a 3x1 col vector
"""
C = ca.vertcat(
    ca.horzcat(0,        0,        -m_v * v),
    ca.horzcat(0,        0,         m_u * u),
    ca.horzcat(m_v * v, -m_u * u,   0),
)


D = ca.diag(ca.vertcat(
    d_lin[0] + d_quad[0] * ca.fabs(u), # casadi function for absolute value
    d_lin[1] + d_quad[1] * ca.fabs(v),
    d_lin[2] + d_quad[2] * ca.fabs(r),
))

"""
Rotation matrix that transforms body velocities into world frame velocity
"""
R = ca.vertcat(
    ca.horzcat(ca.cos(psi), -ca.sin(psi), 0),
    ca.horzcat(ca.sin(psi),  ca.cos(psi), 0),
    ca.horzcat(0,            0,           1),
)

nu_dot = ca.solve(M, tau - C @ nu - D @ nu)  # M nu_dot = tau - C nu - D nu, accelerations according to EoM
eta_dot = R @ nu                             # body velocities -> world frame, derivative of x,y,psi
x_dot = ca.vertcat(eta_dot, nu_dot)          # [x_dot, y_dot, psi_dot, u_dot, v_dot, r_dot]

f = ca.Function("f", [x, tau], [x_dot], ["x", "tau"], ["x_dot"])


"""
RK4 integration: turns the continuous model f (rates of change) into one discrete step F
(state after dt). tau is held constant during the step, as on the vehicle.
"""
def make_rk4(f, dt):
    x = ca.SX.sym("x", 6)      # fresh symbols for F's own inputs
    tau = ca.SX.sym("tau", 3)
    k1 = f(x, tau)                     # rate at the start of the step, call of previous f function definition with the two inputs. 
    k2 = f(x + dt / 2 * k1, tau)       # rate at the midpoint, estimated with k1
    k3 = f(x + dt / 2 * k2, tau)       # rate at the midpoint, estimated with k2
    k4 = f(x + dt * k3, tau)           # rate at the end, estimated with k3
    x_next = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return ca.Function("F", [x, tau], [x_next], ["x", "tau"], ["x_next"])
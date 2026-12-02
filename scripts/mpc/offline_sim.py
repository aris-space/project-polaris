import casadi as ca
import numpy as np
import matplotlib.pyplot as plt
from path import n, p0, t, v_ref

from model import make_rk4, f
from path import v_ref, p0, theta, t, n

tau_max = np.array([50.0, 50.0, 25.0])   # X [N], Y [N], N [N·m]  comes from the sim
N = 30
dt = 0.2

opti = ca.Opti()
X = opti.variable (6, N + 1) #we have N+1 states because we include final state in equation
U = opti.variable (3, N)



"""
cost prefactors on how hard to penalize cross track error and deviation from the velocity reference. Generally defined according to Bryson's rule.
"""

q_c = 1 / 0.5**2                 # 0.5 m off the line "costs" 1
q_v = 1 / 0.1**2                 # 0.1 m/s too slow or fast "costs" 1
R = np.diag(1 / tau_max**2)      # Matrix to penalize control effort

x0 = opti.parameter(6)  #symbolic placeholder for initial value. parameter stay constant during solve, but are updated every run.





def stage_cost(xk, uk, p_path, t, n, v_ref):
    px, py, psi, u, v = xk[0], xk[1], xk[2], xk[3], xk[4]
    e_c = n[0] * (px - p_path[0]) + n[1] * (py - p_path[1])            # distance from the path, we take the dot product with vector n to get the perpendicular distance. 
    v_par = (t[0] * (u * ca.cos(psi) - v * ca.sin(psi))                 # speed along the path, transformed before into world velocities from body velocities. 
             + t[1] * (u * ca.sin(psi) + v * ca.cos(psi)))
    return q_c * e_c**2 + q_v * (v_par - v_ref)**2 + ca.mtimes([uk.T, R, uk])


def total_cost(X, U):
    """Sum of the stage costs over the horizon, plus a terminal term for the last state.
    Builds one symbolic formula in X and U; the solver evaluates it for each candidate plan."""
    J = 0
    for k in range(N):
        J += stage_cost(X[:, k + 1], U[:, k], p0, t, n, v_ref)      # each (state, input) pair
    J += 2 * stage_cost(X[:, N], ca.DM.zeros(3), p0, t, n, v_ref)   # last state, no input after it
    return J



F = make_rk4(f, dt)

opti.subject_to(X[:, 0] == x0)                                     # start at the measurement


"""
Loop runs over all timesteps when defining constraints

"""
for k in range(N):
    opti.subject_to(X[:, k + 1] == F(X[:, k], U[:, k]))            # dynamics
    opti.subject_to(opti.bounded(-tau_max, U[:, k], tau_max))      # force limits

    opti.subject_to(ca.sumsqr(U[:, k] / tau_max) <= 0.7**2 * 3)    # total thrust: at most 70 % of all axes at full



opti.minimize(total_cost(X, U))
opti.solver("ipopt", {"ipopt.print_level": 0, "print_time": False})


# --- Plotting -------------------------------------------------------------------------------



def plot_results(xs, us, dt):
    """xs: states over time (n_steps+1 x 6), us: applied inputs (n_steps x 3)."""
    time_axis = np.arange(len(xs)) * dt
    e_c = n[0] * (xs[:, 0] - p0[0]) + n[1] * (xs[:, 1] - p0[1])
    v_par = (t[0] * (xs[:, 3] * np.cos(xs[:, 2]) - xs[:, 4] * np.sin(xs[:, 2]))
             + t[1] * (xs[:, 3] * np.sin(xs[:, 2]) + xs[:, 4] * np.cos(xs[:, 2])))

    fig, ax = plt.subplots(2, 2, figsize=(11, 7))

    s = np.array([0.0, xs[-1, 0] + 1.0])
    ax[0, 0].plot(p0[0] + s * t[0], p0[1] + s * t[1], "k--", label="path")
    ax[0, 0].plot(xs[:, 0], xs[:, 1], label="vehicle")
    ax[0, 0].set_xlabel("x [m]"); ax[0, 0].set_ylabel("y [m]"); ax[0, 0].legend()
    ax[0, 0].set_title("Trajectory")

    ax[0, 1].plot(time_axis, e_c)
    ax[0, 1].set_xlabel("t [s]"); ax[0, 1].set_ylabel("e_c [m]"); ax[0, 1].set_title("Cross-track error")

    ax[1, 0].plot(time_axis, v_par, label="along path")
    ax[1, 0].axhline(v_ref, color="k", ls="--", label="v_ref")
    ax[1, 0].set_xlabel("t [s]"); ax[1, 0].set_ylabel("speed [m/s]"); ax[1, 0].legend()
    ax[1, 0].set_title("Speed")

    ax[1, 1].step(time_axis[:-1], us, where="post")
    ax[1, 1].legend(["X [N]", "Y [N]", "N [N·m]"])
    ax[1, 1].set_xlabel("t [s]"); ax[1, 1].set_title("Inputs")

    fig.tight_layout()
    plt.show()


# --- Receding-horizon loop ------------------------------------------------------------------
def shift(plan):
    """Shift a plan one step forward and repeat the last column (warm start)."""
    return np.hstack([plan[:, 1:], plan[:, -1:]]) #adds the last column to the plan without the first column


x = np.array([0.0, 1.0, 0.0, 0.0, 0.0, 0.0])      # start: 1 m left of the line, at rest, true measured state at the start. 
X_guess = np.tile(x[:, None], (1, N + 1))          # first guess: stay where you are (6x31 matrix)
U_guess = np.zeros((3, N))
xs, us = [x], []  #records all the states and inputs applied 

for _ in range(200):                               # 200 steps x 0.2 s = 40 s
    opti.set_value(x0, x)                          # new measurement
    opti.set_initial(X, X_guess)                   # warm start
    opti.set_initial(U, U_guess)
    sol = opti.solve()

    u = sol.value(U)[:, 0]                         # apply only the first input
    x = np.array(F(x, u)).flatten()                # plant moves one step (same model for now). for real vehilce this would be actual measured state from ekf. 

    X_guess, U_guess = shift(sol.value(X)), shift(sol.value(U))
    X_guess[:, -1] = np.array(F(X_guess[:, -2], U_guess[:, -1])).flatten() #instead of appending last state and input to the warm start, we take the last state and input and integrate forward. 

plot_results(np.array(xs), np.array(us), dt)

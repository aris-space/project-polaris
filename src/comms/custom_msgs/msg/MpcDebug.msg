# MPC debug output, one message per controller tick. Solver independent (acados, CasADi/IPOPT).
# Published after the command, so it never delays it. One topic per MPC, e.g. mpc/planar/debug.
#
# Planar MPCC: state x = [x, y, psi, u, v, r, theta] (odom frame, body velocities, progress along
# the path in m), nx = 7; input u = [X, Y, N, v_theta] (body forces, progress speed in m/s), nu = 4.

std_msgs/Header header        # stamp: time of the state measurement used; frame_id: odom

# --- Solver ---------------------------------------------------------------------------------------
string solver                 # e.g. "acados", "ipopt"
bool success
string return_status          # solver's own text, e.g. "Solve_Succeeded", "MAXITER", "QP_FAILURE"
int32 iterations              # acados nlp_iter (1 with RTI); IPOPT iter_count
int32 qp_iterations           # acados: sum of QP iterations; 0 for IPOPT
float64 cost                  # objective value of the returned plan
float64[4] residuals          # [stationarity, equality, inequality, complementarity]; NaN if unknown
float64 slack_max             # largest slack over the horizon; 0 without soft constraints
bool warm_start_reset         # true if this solve started cold (first tick or after a failure)

# --- Timing [s] -----------------------------------------------------------------------------------
float64 solve_time            # solver-reported (acados time_tot, IPOPT t_wall_total), else wall clock
float64 loop_time             # state received -> command published
float64 state_age             # solve start - header.stamp (measurement latency)

# --- Plan (first state = the x0 given to the solver) ----------------------------------------------
float64[] x_plan              # planned states, (N+1)*nx, stage-major: [x_0, x_1, ..., x_N]
float64[] u_plan              # planned inputs, N*nu, stage-major: [u_0, ..., u_N-1]
float64[] u_applied           # input actually sent this tick (u_plan[0:nu], neutral on failure)
float64[] u_max               # input bounds used in this solve, nu

# --- Tracking, at x0 ------------------------------------------------------------------------------
float64 cross_track_error     # m, positive to the left of the path
float64 heading_error         # rad, psi - path angle, wrapped to [-pi, pi]
float64 speed_error           # m/s, speed along the path - v_ref
float64 v_ref                 # m/s

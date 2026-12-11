"""Minimal acados node: checks acados at runtime inside the real ROS environment.

It builds the acados getting-started problem (swing-up of a pendulum on a cart) as a ROS node,
generates and compiles the solver into a writable directory, then runs a closed loop at
rate_hz: OCP solve -> apply u0 to a plant (AcadosSimSolver) -> next state. Every
reset_period_s the plant is reset to hanging down, so the hard swing-up is solved repeatedly.

What it checks, compared with running the example by hand:
  - acados works when started by ros2 launch (environment variables, working directory,
    ACADOS_SOURCE_DIR, LD_LIBRARY_PATH, t_renderer, gcc/make in the image)
  - the Python packages acados pulls in (numpy, scipy, casadi) at the versions the image has
  - it runs next to the full vehicle stack (acados_smoke.launch.py with_system:=true): the
    real check is that no *other* node dies, since they share those Python packages

  ros2 run acados_smoke_test acados_smoke_node
  ros2 launch acados_smoke_test acados_smoke.launch.py                    # this node only
  ros2 launch acados_smoke_test acados_smoke.launch.py with_system:=true  # + start_system.launch.py

Output: a version / environment report at startup, then every report_period_s a summary
(solves, failures, solve time mean / max, SQP iterations) in the log and on
/acados_smoke_test/status (std_msgs/String). If setup fails, the traceback is logged and the
process exits with code 1, so ros2 launch reports "process has died".
"""

import os
import platform
import sys
import time
import traceback

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# acados status codes (acados/utils/types.h)
STATUS_NAMES = {
    0: "SUCCESS",
    1: "NAN_DETECTED",
    2: "MAXITER",
    3: "MINSTEP",
    4: "QP_FAILURE",
    5: "READY",
    6: "UNBOUNDED",
    7: "TIMEOUT",
}
# In a control loop a capped solve (MAXITER / TIMEOUT) still gives a usable input.
USABLE_STATUS = {0, 2, 7}

X_HANGING = [0.0, 3.141592653589793, 0.0, 0.0]  # cart pos, angle (0 = upright), vel, ang. vel


def version_report() -> list:
    """Versions and environment that decide whether acados works at runtime."""
    lines = [
        f"python {platform.python_version()} ({sys.executable}), machine {platform.machine()}",
        f"uid {os.getuid()}, cwd {os.getcwd()}",
        f"ACADOS_SOURCE_DIR={os.environ.get('ACADOS_SOURCE_DIR', '<unset>')}",
        "LD_LIBRARY_PATH has acados: "
        + str(any("acados" in p for p in os.environ.get("LD_LIBRARY_PATH", "").split(":"))),
    ]
    for mod in ("numpy", "scipy", "casadi", "acados_template"):
        try:
            m = __import__(mod)
            lines.append(f"{mod} {getattr(m, '__version__', '?')} from {os.path.dirname(m.__file__)}")
        except Exception as e:  # report every failing import, do not stop at the first
            lines.append(f"{mod} IMPORT FAILED: {type(e).__name__}: {e}")
    acados_dir = os.environ.get("ACADOS_SOURCE_DIR", "/opt/acados")
    renderer = os.path.join(acados_dir, "bin", "t_renderer")
    lines.append(f"t_renderer {renderer}: exists={os.path.isfile(renderer)}, "
                 f"executable={os.access(renderer, os.X_OK)}")
    return lines


def pendulum_model():
    """Cart-pole from the acados getting-started example (pendulum_model.py)."""
    import casadi as ca
    from acados_template import AcadosModel

    M, m, g, length = 1.0, 0.1, 9.81, 0.8
    x1, theta, v1, dtheta = (ca.SX.sym(n) for n in ("x1", "theta", "v1", "dtheta"))
    x = ca.vertcat(x1, theta, v1, dtheta)
    F = ca.SX.sym("F")
    xdot = ca.SX.sym("xdot", 4)

    c, s = ca.cos(theta), ca.sin(theta)
    den = M + m - m * c * c
    f_expl = ca.vertcat(
        v1,
        dtheta,
        (-m * length * s * dtheta * dtheta + m * g * c * s + F) / den,
        (-m * length * c * s * dtheta * dtheta + F * c + (M + m) * g * s) / (length * den),
    )

    model = AcadosModel()
    model.name = "smoke_pendulum"
    model.x, model.u, model.xdot = x, ca.vertcat(F), xdot
    model.f_expl_expr = f_expl
    model.f_impl_expr = xdot - f_expl
    return model


class AcadosSmokeNode(Node):
    def __init__(self):
        super().__init__("acados_smoke_node")
        default_root = os.environ.get("ACADOS_CODEGEN_ROOT", "/ros2_ws/acados_generated")
        self.declare_parameter("codegen_dir", os.path.join(default_root, "acados_smoke_test"))
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("reset_period_s", 5.0)
        self.declare_parameter("report_period_s", 5.0)
        self.declare_parameter("nlp_solver_type", "SQP")  # SQP or SQP_RTI
        self.declare_parameter("max_iter", 20)
        self.declare_parameter("exit_after_s", 0.0)  # 0 = run until stopped

        for line in version_report():
            self.get_logger().info(line)

        t0 = time.monotonic()
        self.ocp_solver, self.plant, self.N = self.build_solvers()
        self.get_logger().info(f"codegen + build done in {time.monotonic() - t0:.2f} s "
                               f"(once at startup, not per solve)")

        self.status_pub = self.create_publisher(String, "acados_smoke_test/status", 10)
        self.x = list(X_HANGING)
        self.t_start = self.t_reset = self.t_report = time.monotonic()
        self.reset_stats()
        self.total_solves = self.total_failures = 0

        rate = self.get_parameter("rate_hz").value
        self.dt = 1.0 / rate
        self.timer = self.create_timer(self.dt, self.step)
        self.get_logger().info(f"closed loop running at {rate:.1f} Hz")

    def build_solvers(self):
        import numpy as np
        from acados_template import AcadosOcp, AcadosOcpSolver, AcadosSim, AcadosSimSolver

        out = self.get_parameter("codegen_dir").value
        os.makedirs(out, exist_ok=True)
        self.get_logger().info(f"generated code goes to {out}")

        ocp = AcadosOcp()
        ocp.model = pendulum_model()
        # One shooting interval = one control period, so the plant applies u0 for exactly as long
        # as the OCP assumes.
        nx, nu, Tf = 4, 1, 1.0
        N = max(1, round(Tf * self.get_parameter("rate_hz").value))
        ocp.solver_options.N_horizon = N
        ocp.solver_options.tf = Tf

        Q = 2 * np.diag([1e3, 1e3, 1e-2, 1e-2])
        R = 2 * np.diag([1e-2])
        ocp.cost.cost_type = "LINEAR_LS"
        ocp.cost.cost_type_e = "LINEAR_LS"
        ocp.cost.W = np.block([[Q, np.zeros((nx, nu))], [np.zeros((nu, nx)), R]])
        ocp.cost.W_e = Q
        ocp.cost.Vx = np.vstack([np.eye(nx), np.zeros((nu, nx))])
        ocp.cost.Vu = np.vstack([np.zeros((nx, nu)), np.eye(nu)])
        ocp.cost.Vx_e = np.eye(nx)
        ocp.cost.yref = np.zeros(nx + nu)
        ocp.cost.yref_e = np.zeros(nx)

        ocp.constraints.lbu = np.array([-80.0])
        ocp.constraints.ubu = np.array([80.0])
        ocp.constraints.idxbu = np.array([0])
        ocp.constraints.x0 = np.array(X_HANGING)

        opts = ocp.solver_options
        opts.qp_solver = "PARTIAL_CONDENSING_HPIPM"
        opts.hessian_approx = "GAUSS_NEWTON"
        opts.integrator_type = "IRK"
        opts.nlp_solver_type = self.get_parameter("nlp_solver_type").value
        if opts.nlp_solver_type == "SQP":
            opts.globalization = "MERIT_BACKTRACKING"
            opts.nlp_solver_max_iter = int(self.get_parameter("max_iter").value)
            opts.tol = 1e-4

        ocp.code_gen_options.code_export_directory = os.path.join(out, "ocp", "c_generated_code")
        # json_file must be a bare file name: acados writes it into code_export_directory.
        ocp.code_gen_options.json_file = "acados_ocp.json"
        ocp_solver = AcadosOcpSolver(ocp, verbose=False)

        # Plant: same model, integrated over one control period.
        sim = AcadosSim()
        sim.model = pendulum_model()
        sim.solver_options.T = 1.0 / self.get_parameter("rate_hz").value
        sim.solver_options.integrator_type = "IRK"
        sim.code_gen_options.code_export_directory = os.path.join(out, "sim", "c_generated_code")
        sim.code_gen_options.json_file = "acados_sim.json"
        plant = AcadosSimSolver(sim, verbose=False)

        return ocp_solver, plant, N

    def reset_stats(self):
        self.times_ms, self.iters, self.failures = [], [], {}

    def step(self):
        import numpy as np

        now = time.monotonic()
        if now - self.t_reset >= self.get_parameter("reset_period_s").value:
            self.x = list(X_HANGING)
            self.t_reset = now
            self.ocp_solver.reset()  # the old warm start (upright) is useless for hanging

        x0 = np.array(self.x)
        self.ocp_solver.set(0, "lbx", x0)
        self.ocp_solver.set(0, "ubx", x0)
        status = self.ocp_solver.solve()
        self.total_solves += 1
        self.times_ms.append(1e3 * self.ocp_solver.get_stats("time_tot"))
        self.iters.append(int(self.ocp_solver.get_stats("sqp_iter")))

        if status in USABLE_STATUS:
            u0 = self.ocp_solver.get(0, "u")
        else:
            name = STATUS_NAMES.get(status, str(status))
            self.failures[name] = self.failures.get(name, 0) + 1
            self.total_failures += 1
            u0 = np.zeros(1)
            # A failed solve leaves a bad iterate; warm-starting from it fails again.
            self.ocp_solver.reset()

        self.plant.set("x", x0)
        self.plant.set("u", u0)
        if self.plant.solve() != 0:
            self.get_logger().error("plant integrator failed, resetting state")
            self.x = list(X_HANGING)
        else:
            self.x = list(self.plant.get("x"))

        if now - self.t_report >= self.get_parameter("report_period_s").value:
            self.report()
            self.t_report = now

        exit_after = self.get_parameter("exit_after_s").value
        if exit_after > 0 and now - self.t_start >= exit_after:
            self.report()
            self.get_logger().info(f"exit_after_s reached: {self.total_solves} solves, "
                                   f"{self.total_failures} failed")
            self.timer.cancel()
            raise SystemExit(1 if self.total_failures else 0)

    def report(self):
        if not self.times_ms:
            return
        t, it = self.times_ms, self.iters
        msg = (f"solves {len(t)} (total {self.total_solves}), "
               f"time mean {sum(t) / len(t):.2f} ms max {max(t):.2f} ms "
               f"(budget {1e3 * self.dt:.0f} ms), iters mean {sum(it) / len(it):.1f} max {max(it)}, "
               f"failures {self.failures or 0}, theta {self.x[1]:+.2f} rad")
        (self.get_logger().warn if self.failures else self.get_logger().info)(msg)
        self.status_pub.publish(String(data=msg))
        self.reset_stats()


def main(args=None):
    rclpy.init(args=args)
    code = 0
    node = None
    try:
        node = AcadosSmokeNode()
        rclpy.spin(node)
    except SystemExit as e:
        code = e.code or 0
    except KeyboardInterrupt:
        pass
    except Exception:
        msg = traceback.format_exc()
        if node is not None:
            node.get_logger().fatal(f"acados smoke test failed:\n{msg}")
        else:
            print(f"[acados_smoke_node] FATAL: acados smoke test failed during setup:\n{msg}",
                  file=sys.stderr, flush=True)
        code = 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()

"""The node that runs a student controller against the Gazebo FR3.

At every ``/joint_states`` message (1 kHz, simulation time) it:

1. SETTLE  brings the arm to ``initial_q`` of the task YAML in ``settle_time`` s (it
           sags a little while the controllers start) and holds it there until
           it has really stopped, so the run starts from rest;
2. RUN     calls ``Controller.update(t, q, dq)`` at ``control_rate`` Hz, clips the
           torque to the FR3 limits, adds the virtual wall's ``J_c^T F`` and
           publishes on ``/fr3_effort_controller/commands``;
3. DONE    after ``duration`` s, when the controller sets ``done``, or on a
           safety stop (joint limit, speed limit, exception): saves the log,
           holds the robot with joint damping, and exits if ``exit_on_done``.

Gazebo adds g(q) to whatever is published (as the real robot does).
An independent momentum observer and threshold detector monitor the delayed,
clipped actuator torque. Controllers can subscribe to detection onsets through
an optional startup hook; notification and reaction stay outside this runner.
The virtual wall torque is kept out of the observer input.
Optional realism: Gaussian noise on the q, dq the controller sees (``noise_q``,
``noise_dq``); the log and the wall always use the true state. The runner also
warns when the hand body (not only the fingertip) goes into the wall.
Collision-onset and hand-body warning messages are queued until the run ends,
keeping terminal I/O out of the control callback; monitoring and detection
callbacks remain synchronous. ``callback_ms`` measures the complete RUN
callback from entry through monitoring, control, wall evaluation, publishing and log-row
construction, excluding final saving and deferred console output.
The log is one ``.npz`` per run in ``log_dir``; see :mod:`fr3_sim.analysis.plot_run`.
"""
from __future__ import annotations

import json
import os
import signal
import time
import traceback
from datetime import datetime

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from fr3_sim.simulation.applied_torque import AppliedTorqueHistory
from fr3_sim.simulation.body_check import body_depth
from fr3_sim.monitoring.collision_monitor import CollisionMonitor
from fr3_sim.controllers.loading import load_controller_class, resolve_controller_path
from fr3_sim.simulation.fr3_model import DQ_MAX, Q_MAX, Q_MIN, TAU_MAX, FR3Model
from fr3_sim.simulation.robot_description import ARM_JOINTS
from fr3_sim.analysis.timing import timing_metrics
from fr3_sim.simulation.wall import Wall
from fr3_sim.simulation.circular_experiment import resolve_circular_experiment

HOLD_KP = np.array([600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0])
HOLD_KD = np.array([50.0, 50.0, 50.0, 30.0, 25.0, 25.0, 15.0])
STOP_KD = np.array([30.0, 30.0, 30.0, 20.0, 10.0, 10.0, 5.0])
Q_MARGIN = 0.05        # [rad] safety stop this close to a joint limit
#: The run starts only when the arm is this close to initial_q and this still:
#: a fixed hold left joint 6 coasting at 0.03 rad/s in some runs, which a zero
#: torque command then keeps forever (36 mm drift in 5 s).
SETTLED_Q, SETTLED_DQ = 1e-3, 3e-4        # [rad], [rad/s]
SETTLE_TIMEOUT = 5.0                      # [s] beyond settle_time: start anyway, warn
#: A torque published after joint-state sample k acts on the plant during
#: (k+1, k+2], one sample later than one would assume: measured with the
#: momentum observer (residual 0.11 instead of 0.49 N m without contact).
LATENCY_SAMPLES = 1
PLANT_STEP = 1e-3


def _load_yaml(path: str) -> dict:
    if not path:
        return {}
    with open(path) as f:
        return yaml.safe_load(f) or {}


class Runner(Node):

    def __init__(self):
        # no rosout: the last messages are logged after Ctrl+C has shut ROS down
        super().__init__('student_runner', enable_rosout=False)
        P = {
            'urdf_path': '', 'controller': '', 'task_config': '', 'wall_config': '',
            'duration': 20.0, 'control_rate': 1000.0, 'real_time_factor': 0.20,
            'circle_experiment': '',
            'settle_time': 2.0,
            'log_dir': 'runs', 'run_name': '', 'exit_on_done': True, 'wall_enabled': True,
            'stop_at_detachment': False, 'noise_q': 0.0, 'noise_dq': 0.0, 'seed': 0,
            'mass_error': 0.0, 'joint_friction': False,
            'observer_enabled': True, 'observer_config': '',
        }
        for k, v in P.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731

        with open(g('urdf_path')) as f:
            self.robot = FR3Model(f.read())
        self.params, wall_config = resolve_circular_experiment(
            _load_yaml(g('task_config')), _load_yaml(g('wall_config')),
            experiment=g('circle_experiment'),
        )
        self.wall = Wall.from_dict(wall_config)
        self.wall.enabled = bool(g('wall_enabled'))
        self.duration = float(g('duration'))
        self.dt_ctrl = 1.0 / float(g('control_rate'))
        self.requested_real_time_factor = float(g('real_time_factor'))
        if not np.isfinite(self.requested_real_time_factor) or self.requested_real_time_factor <= 0.0:
            raise ValueError('real_time_factor must be positive and finite')
        self.settle_time = float(g('settle_time'))
        self.exit_on_done = bool(g('exit_on_done'))
        self.stop_at_detachment = bool(g('stop_at_detachment'))
        self.had_contact = False
        self.noise_q, self.noise_dq = float(g('noise_q')), float(g('noise_dq'))
        self.rng = np.random.default_rng(int(g('seed')))
        self.realism = {k: g(k) for k in ('noise_q', 'noise_dq', 'seed', 'mass_error',
                                          'joint_friction')}
        self.hand_depth, self.hand_warned = 0.0, False
        self.controller_path = resolve_controller_path(g('controller'))
        name = g('run_name') or os.path.splitext(os.path.basename(self.controller_path))[0]
        os.makedirs(g('log_dir'), exist_ok=True)
        self.log_path = os.path.join(
            g('log_dir'), f'{name}_{datetime.now().strftime("%Y%m%d_%H%M%S")}.npz')

        cls = load_controller_class(self.controller_path)
        # Share only static geometry, never the wall object or its true forces.
        controller_params = dict(self.params)
        controller_params['wall_geometry'] = {
            'point': self.wall.point.tolist(), 'normal': self.wall.normal.tolist(),
        }
        self.ctrl = cls(self.robot, controller_params, self.dt_ctrl)
        self.collision_monitor = CollisionMonitor.from_yaml(
            self.robot, g('observer_config'), enabled=bool(g('observer_enabled')))
        self.ctrl.bind_collision_monitor(self.collision_monitor)

        self.pub = self.create_publisher(Float64MultiArray, '/fr3_effort_controller/commands', 10)
        self.sub = self.create_subscription(JointState, '/joint_states', self._on_js,
                                            QoSProfile(depth=1))
        self.phase = 'WAIT'
        self.t0_sim = None
        self.t0_sim_ns = None
        self.t_last_ctrl = -np.inf
        self.tau_ctrl = np.zeros(7)
        self.torque_history = AppliedTorqueHistory(delay=LATENCY_SAMPLES * PLANT_STEP)
        self.ctrl.plant_step = PLANT_STEP
        self.ctrl.actuator_delay = self.torque_history.delay
        self.last_sample_time = None
        self.last_control_time = None
        self.tau_raw = np.zeros(7)
        self.ctrl_ms = 0.0
        self.rows = []
        self.user_rows = []
        self._pending_run_messages = []
        self.stop_reason = ''
        self.wall_t0 = None
        self.get_logger().info(
            f'controller={self.controller_path}  duration={self.duration}s  '
            f'rate={1 / self.dt_ctrl:.0f}Hz  wall={"on" if self.wall.enabled else "off"}  '
            f'observer={"on" if self.collision_monitor.enabled else "off"}  '
            f'realism={self.realism}  log={self.log_path}')

    # ── main loop ─────────────────────────────────────────────────────────────
    def _on_js(self, msg: JointState):
        callback_start = time.perf_counter()
        try:
            idx = [msg.name.index(j) for j in ARM_JOINTS]
        except ValueError:
            return
        q = np.array([msg.position[i] for i in idx])
        dq = np.array([msg.velocity[i] for i in idx])
        t_sim = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        t_sim_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        previous_sample_time = self.last_sample_time
        if previous_sample_time is not None and t_sim <= previous_sample_time:
            return
        self.last_sample_time = t_sim

        if self.phase == 'WAIT':
            self.phase, self.t_settle0, self.q_found = 'SETTLE', t_sim, q.copy()
            self.q_goal = np.asarray(self.params.get('initial_q', q), float)
            self.get_logger().info('robot found, moving to initial_q')
        if self.phase == 'SETTLE':
            # smooth move to q_goal in the first 3/4 of the settle time, then hold
            u = min((t_sim - self.t_settle0) / (0.75 * self.settle_time), 1.0)
            q_ref = self.q_found + (3 * u ** 2 - 2 * u ** 3) * (self.q_goal - self.q_found)
            tau_hold = HOLD_KP * (q_ref - q) - HOLD_KD * dq
            self._publish(tau_hold)
            self.torque_history.record(t_sim, tau_hold)
            self.ctrl.tau_pending = tau_hold
            elapsed = t_sim - self.t_settle0
            err, speed = np.max(np.abs(q - self.q_goal)), np.max(np.abs(dq))
            settled = err < SETTLED_Q and speed < SETTLED_DQ
            if elapsed >= self.settle_time and (settled or
                                                elapsed >= self.settle_time + SETTLE_TIMEOUT):
                # Start the reference clock at the first actual RUN sample.
                # Startup logging or a delayed state must not advance a ramp
                # before the controller has sent its first command.
                self.phase, self.t0_sim, self.t0_sim_ns, self.wall_t0 = 'RUN', None, None, None
                self.last_control_time = t_sim
                message = (
                    f'RUN started after {elapsed:.1f} s of settling: |q - initial_q| = '
                    f'{err:.4f} rad, |dq| = {speed:.4f} rad/s'
                    + ('' if settled else '  (NOT fully at rest: check initial_q)'))
                if settled:
                    self.get_logger().info(message)
                else:
                    self.get_logger().warn(message)
            return
        if self.phase == 'DONE':
            self._publish(-STOP_KD * dq)
            return

        if self.t0_sim is None:
            self.t0_sim = t_sim
            self.t0_sim_ns = t_sim_ns
            self.wall_t0 = time.monotonic()
        # Subtract integer stamps before converting to seconds, so a large
        # absolute origin cannot round an exact duration boundary down.
        t = (t_sim_ns - self.t0_sim_ns) / 1_000_000_000
        # The command acting on this interval was already clipped before being
        # recorded. It excludes the wall, and gravity cancels the plugin's g(q).
        tau_applied = self.torque_history.mean(previous_sample_time, t_sim)
        q_m = q + self.noise_q * self.rng.standard_normal(7)
        dq_m = dq + self.noise_dq * self.rng.standard_normal(7)
        try:
            message = self.collision_monitor.update(t, q_m, dq_m, tau_applied)
            if message is not None:
                self._pending_run_messages.append(('info', message))
        except Exception:
            self.get_logger().error(traceback.format_exc())
            self._finish('exception in momentum observer')
            return
        reason = self._safety(q, dq)
        controller_updated = False
        if not reason and t >= self.t_last_ctrl + self.dt_ctrl - 1e-6:
            self.t_last_ctrl = t
            # what acted on the robot over the samples since the last update
            self.ctrl.tau_applied = self.torque_history.mean(self.last_control_time, t_sim)
            self.last_control_time = t_sim
            controller_updated = True
            try:
                c0 = time.perf_counter()
                try:
                    tau = np.asarray(self.ctrl.update(t, q_m, dq_m), float).reshape(7)
                finally:
                    self.ctrl_ms = 1e3 * (time.perf_counter() - c0)
                if not np.all(np.isfinite(tau)):
                    raise ValueError(f'non-finite torque {tau}')
            except Exception:  # the student's code: report and stop safely
                self.get_logger().error(traceback.format_exc())
                tau, reason = np.zeros(7), 'exception in Controller.update'
            self.tau_raw = tau
            self.tau_ctrl = np.clip(tau, -TAU_MAX, TAU_MAX)
            self.user_rows.append((len(self.rows), dict(self.ctrl.log)))
            if self.ctrl.done and not reason:
                reason = 'controller set done'
                # New controllers may provide a specific failure explanation;
                # existing controllers keep their original termination behavior.
                failure = getattr(self.ctrl, 'failure_reason', '')
                if failure:
                    reason += ': ' + str(failure)

        p, _ = self.robot.pose(q)
        Jc = self.robot.jacobian_pos(q)
        v = Jc @ dq
        F, f_n, delta, v_n = self.wall.contact(p, v)
        tau_wall = Jc.T @ F
        self._publish(self.tau_ctrl + tau_wall)
        self.torque_history.record(t_sim, self.tau_ctrl)
        self.ctrl.tau_pending = self.tau_ctrl
        if self.wall.enabled and len(self.rows) % 5 == 0:
            self.hand_depth = body_depth(self.robot, q, self.wall)
            if (not self.hand_warned and self.hand_depth > 0.005
                    and self.hand_depth > max(delta, 0.0) + 0.005):
                self.hand_warned = True
                self._pending_run_messages.append(('warn',
                    f't = {t:.2f} s: the HAND BODY is {1e3 * self.hand_depth:.0f} mm inside the '
                    f'wall, but the wall only pushes the fingertip. Keep the tool pointing at the '
                    f'wall (e.g. control the orientation too). Logged as hand_depth.'))
        self.rows.append(np.concatenate([
            [t], q, dq, self.tau_raw, self.tau_ctrl, tau_applied, tau_wall, p, v, F,
            [f_n, delta, v_n, float(f_n > 0), self.hand_depth, self.ctrl_ms,
             float(controller_updated),
             time.monotonic() - self.wall_t0,
             1e3 * (time.perf_counter() - callback_start)]]))

        self.had_contact |= f_n > 0
        if not reason and self.stop_at_detachment and self.had_contact and delta < 0:
            reason = 'first detachment'
        if not reason and t >= self.duration:
            reason = 'duration reached'
        # Fill the appended row only after all RUN work. Saving and deferred
        # console output happen after this measurement and cannot affect it.
        self.rows[-1][-1] = 1e3 * (time.perf_counter() - callback_start)
        if reason:
            self._finish(reason)

    def _safety(self, q, dq) -> str:
        bad_q = np.where((q < Q_MIN + Q_MARGIN) | (q > Q_MAX - Q_MARGIN))[0]
        if bad_q.size:
            return f'SAFETY STOP: joint {bad_q[0] + 1} at {q[bad_q[0]]:.3f} rad, near its limit'
        bad_v = np.where(np.abs(dq) > DQ_MAX)[0]
        if bad_v.size:
            return f'SAFETY STOP: joint {bad_v[0] + 1} speed {dq[bad_v[0]]:.2f} rad/s over limit'
        return ''

    def _publish(self, tau):
        self.pub.publish(Float64MultiArray(data=[float(x) for x in tau]))

    # ── end of run ────────────────────────────────────────────────────────────
    def _finish(self, reason: str):
        self.phase, self.stop_reason = 'DONE', reason
        if reason.startswith(('SAFETY', 'exception')):
            self.get_logger().warn(f'run ended: {reason}')
        else:
            self.get_logger().info(f'run ended: {reason}')
        try:
            self._save()
        finally:
            self._flush_run_messages()
        if self.exit_on_done:
            raise SystemExit(0)

    def _flush_run_messages(self):
        messages, self._pending_run_messages = self._pending_run_messages, []
        # rclpy caches severity per call site; each level needs its own line.
        for severity, message in messages:
            if severity == 'info':
                self.get_logger().info(message)
            elif severity == 'warn':
                self.get_logger().warn(message)
            else:
                raise ValueError(f'unsupported deferred log severity: {severity!r}')

    def _save(self):
        R = np.array(self.rows)
        if R.size == 0:
            self.get_logger().warn('nothing to save')
            return
        cols, k, out = [('t', 1), ('q', 7), ('dq', 7), ('tau_cmd', 7), ('tau', 7),
                        ('tau_applied', 7), ('tau_wall', 7), ('p', 3), ('v', 3), ('F', 3), ('F_n', 1),
                        ('delta', 1), ('v_n', 1), ('contact', 1), ('hand_depth', 1), ('ctrl_ms', 1),
                        ('controller_updated', 1), ('wall_clock', 1),
                        ('callback_ms', 1)], 0, {}
        for name, n in cols:
            out[name] = R[:, k] if n == 1 else R[:, k:k + n]
            k += n
        out['controller_updated'] = out['controller_updated'].astype(bool)
        # student log: forward-filled onto every plant sample
        keys = sorted({key for _, d in self.user_rows for key in d})
        for key in keys:
            first = next(np.asarray(d[key], float) for _, d in self.user_rows if key in d)
            arr = np.full((len(R),) + first.shape, np.nan)
            for (i0, d), nxt in zip(self.user_rows, self.user_rows[1:] + [(len(R), {})]):
                if key in d:
                    arr[i0:nxt[0]] = np.asarray(d[key], float)
            out['user_' + key] = arr
        out.update(self.collision_monitor.export_log(out['t']))
        meta = {'controller': self.controller_path, 'params': self.params,
                'wall': {'point': self.wall.point.tolist(), 'normal': self.wall.normal.tolist(),
                         'stiffness': self.wall.stiffness, 'damping': self.wall.damping,
                          'friction_coefficient': self.wall.friction_coefficient,
                          'friction_velocity_scale': self.wall.friction_velocity_scale,
                         'enabled': self.wall.enabled},
                'control_rate': 1.0 / self.dt_ctrl, 'duration': self.duration,
                'run_time_origin': 'first RUN joint-state sample',
                'real_time_factor_requested': self.requested_real_time_factor,
                'numeric_threads': {name: os.environ.get(name) for name in
                                    ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS',
                                     'MKL_NUM_THREADS', 'BLIS_NUM_THREADS')},
                'realism': self.realism,
                'observer': self.collision_monitor.metadata(self.torque_history.delay),
                'stop_reason': self.stop_reason}
        timing = timing_metrics(dict(out, meta=meta))
        meta['timing'] = timing
        np.savez(self.log_path, meta=json.dumps(meta), **out)
        t, wc = out['t'], out['wall_clock']
        rtf = (t[-1] - t[0]) / max(wc[-1] - wc[0], 1e-9)
        dropped = timing['missed_samples_pct']
        if dropped > 2.0:
            self.get_logger().warn(
                f'{dropped:.1f}% of the 1 kHz joint states were missed: the runner did not '
                f'keep up. Reduce real_time_factor or control_rate.')
        calls = timing['controller_updates']
        controller_summary = (
            f'controller {timing["controller_ms_mean"]:.2f} ms mean / '
            f'{timing["controller_ms_p95"]:.2f} ms p95 / '
            f'{timing["controller_ms_max"]:.2f} ms max'
            if calls else 'no controller updates')
        self.get_logger().info(
            f'saved {self.log_path}  ({len(R)} samples, {t[-1]:.2f} s sim, real-time factor '
            f'{rtf:.2f}, {controller_summary}, peak normal wall force {np.max(out["F_n"]):.2f} N)')
        if calls:
            self.get_logger().info(
                f'Controller.update wall time exceeded the nominal real-time period '
                f'{timing["controller_period_ms"]:.3f} ms (RTF=1): '
                f'{timing["controller_update_over_period_count"]}/{calls} calls '
                f'({timing["controller_update_over_period_pct"]:.2f}%). '
                f'Plant sample intervals over 1 ms simulated: '
                f'{timing["sample_intervals_over_1ms"]}/{max(len(t) - 1, 0)} '
                f'({timing["sample_intervals_over_1ms_pct"]:.2f}%).')
        if timing.get('callback_samples'):
            update_wall_summary = (
                f'{timing["controller_wall_period_ms_requested"]:.3f} ms per controller update '
                + (f'({timing["controller_update_over_requested_wall_period_pct"]:.2f}% updates over budget)'
                   if calls else '(no controller updates)'))
            self.get_logger().info(
                f'RUN callback {timing["callback_ms_mean"]:.2f} ms mean / '
                f'{timing["callback_ms_p95"]:.2f} ms p95 / '
                f'{timing["callback_ms_max"]:.2f} ms max; requested wall budget at '
                f'RTF={self.requested_real_time_factor:g}: '
                f'{timing["plant_wall_period_ms_requested"]:.3f} ms per plant sample '
                f'({timing["callback_over_requested_wall_period_pct"]:.2f}% callbacks over budget), '
                f'{update_wall_summary}.')


def _save_interrupted(node):
    try:
        if node.phase not in ('DONE', 'WAIT') and node.rows:
            node.stop_reason = node.stop_reason or 'interrupted (Ctrl+C)'
            node._save()
    finally:
        node._flush_run_messages()


def main():
    rclpy.init()
    node = Runner()
    try:
        rclpy.spin(node)
    except Exception as exc:  # noqa: BLE001
        # Ctrl+C shuts the ROS context down, and a callback in progress then
        # fails with a RuntimeError: that is an interruption too. With ROS
        # still running, an exception is a real error: report it.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if rclpy.ok():
            node.get_logger().error(f'runner error: {exc!r}')
        _save_interrupted(node)
    except (SystemExit, KeyboardInterrupt):
        # Ctrl+C reaches this process twice (terminal + launch): ignore the
        # second one, so it cannot interrupt the save or the clean-up.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        _save_interrupted(node)
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

"""The build process of mpc_commander (build_process: true): an MPCCommander in a child process (its own interpreter
and GIL) that only builds and solves the QP on the inputs the node sends, on the node's clock; and the CPU policy
(pinning, nice, SCHED_FIFO) of both processes."""

import copy
import os
import time

from rclpy.time import Time


def parse_cpus(spec: str):
    """'0-5' / '0,2,4' / '0-3,8' -> sorted list of CPU indices; '' -> []."""
    cpus = set()
    for part in str(spec).replace(' ', '').split(','):
        if not part:
            continue
        lo, _, hi = part.partition('-')
        cpus.update(range(int(lo), int(hi or lo) + 1))
    return sorted(cpus)


def apply_cpu_policy(cpus, nice, logger=None, who='mpc', rt_priority=0):
    """Pin every thread of this process to cpus (all of them: DDS and executor threads started before too), set its
    nice value (< 0 needs RLIMIT_NICE: ulimits nice in docker-compose.yml) and, with rt_priority > 0, SCHED_FIFO at
    that priority (RLIMIT_RTPRIO 99 in the container, as the CBF's QP tick). Errors are logged, never raised."""
    try:
        if cpus:
            for tid in os.listdir('/proc/self/task'):
                try:
                    os.sched_setaffinity(int(tid), cpus)
                except OSError:
                    pass
        if nice:
            for tid in os.listdir('/proc/self/task'):
                try:
                    os.setpriority(os.PRIO_PROCESS, int(tid), int(nice))
                except OSError:
                    pass
        if rt_priority > 0:
            for tid in os.listdir('/proc/self/task'):
                try:
                    os.sched_setscheduler(int(tid), os.SCHED_FIFO, os.sched_param(int(rt_priority)))
                except OSError:
                    pass
        if logger is not None and (cpus or nice or rt_priority):
            policy = 'SCHED_FIFO %d' % os.sched_getparam(0).sched_priority \
                if os.sched_getscheduler(0) == os.SCHED_FIFO else 'SCHED_OTHER'
            logger.info(f'{who}: CPUs {sorted(os.sched_getaffinity(0))}, nice {os.getpriority(os.PRIO_PROCESS, 0)}, '
                        f'{policy}')
    except Exception as exc:     # a policy that cannot be applied leaves the OS defaults
        if logger is not None:
            logger.warn(f'{who}: CPU policy not applied: {exc}')


class _Capture:
    """A publisher that keeps what is published (the build process hands it back to the node)."""
    def __init__(self):
        self.items = []

    def publish(self, msg):
        self.items.append(copy.deepcopy(msg))

    def take(self):
        items, self.items = self.items, []
        return items


def build_worker_main(conn, overrides):
    """The build process: an MPCCommander that only builds (control_loop) on the inputs the node sends, on the
    node's clock; nothing of it is on ROS (private context on an unused domain, timers gone, publishers captured)."""
    import signal
    import rclpy
    from rclpy.clock import ClockType
    from rclpy.parameter import Parameter
    # Ctrl-C reaches the whole process group: the node stops this process itself ('stop', then terminate)
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    apply_cpu_policy(parse_cpus(overrides.get('cpus', '')), int(overrides.get('nice', 0)), None)
    ctx = rclpy.Context()
    # without rclpy's signal handlers: they would replace the SIG_IGN above, and a Ctrl-C would shut this
    # context down before the node, which then logged 'no answer' at every stop (7/12/2026 twin)
    rclpy.init(context=ctx, domain_id=231, signal_handler_options=rclpy.SignalHandlerOptions.NO)
    from franka_experiments.nodes.mpc_commander import MPCCommander
    node = MPCCommander(context=ctx, parameter_overrides=[Parameter(k, value=v) for k, v in overrides.items()
                                                          if k != 'use_sim_time'])
    node.destroy_timer(node.timer)
    if getattr(node, 'fast_timer', None) is not None:
        node.destroy_timer(node.fast_timer)
    for sub in list(node.subscriptions):
        node.destroy_subscription(sub)
    node.fast_takes_command = True
    pub, diag, plan, sp = _Capture(), _Capture(), _Capture(), _Capture()
    node.pub, node.diag_pub, node.plan_pub, node.sp_pub = pub, diag, plan, sp
    clock_now = [0]
    clock_type = ClockType.ROS_TIME     # a node's clock (and Time.from_msg) is ROS_TIME, with or without sim time
    T = lambda ns: Time(nanoseconds=int(ns), clock_type=clock_type)
    node.get_clock = lambda: type('C', (), {'now': staticmethod(lambda: T(clock_now[0]))})()
    unstamp = lambda pair: None if pair is None else (pair[0], T(pair[1]))
    conn.send(('ready',))
    while True:
        try:
            item = conn.recv()
        except (EOFError, OSError):
            break
        if item[0] == 'stop':
            break
        if item[0] == 'arm':
            _, side, msg, recv_ns = item
            clock_now[0] = recv_ns
            node.arm_state_cb(msg, side)
            continue
        if item[0] == 'body':
            node.body_cb(item[1])
            continue
        b = item[1]
        clock_now[0] = b['now_ns']
        node.latest_joint_state, node.latest_q, node.last_qdot = unstamp(b['joint_state']), b['latest_q'], b['last_qdot']
        node.latest_task_trajectory, node.latest_task_clock = unstamp(b['task']), unstamp(b['task_clock'])
        node.latest_qddot_safe, node.obstacles.latest_depth = unstamp(b['qddot_safe']), unstamp(b['depth'])
        node.obstacles.spheres = b['spheres']
        node.obstacles.sphere_received = None if b['sphere_received_ns'] is None else T(b['sphere_received_ns'])
        node.stop_end = None if b['stop_end_ns'] is None else T(b['stop_end_ns'])
        node.U, node.t_plan, node.u_prev, node.q_home = b['U'], b['t_plan'], b['u_prev'], b['q_home']
        node.latest_shield = unstamp(b.get('shield'))
        node.fast_problem = None
        started = time.perf_counter()
        node.control_loop()
        conn.send(('result', {
            'build_ms': 1e3 * (time.perf_counter() - started), 'failures': node.failures,
            't_build_ns': node.t_build.nanoseconds if node.t_build is not None else b['now_ns'],
            'U': node.U, 'problem': None if node.fast_problem is None else node.fast_problem.transfer_state(),
            't_plan': node.t_plan, 't0_build': node.t0_build,
            't_solve_ns': node.t_solve.nanoseconds if node.t_solve is not None else b['now_ns'],
            'fast_ready': node.fast_ready, 'published': [list(m.data) for m in pub.take()],
            'diag': diag.take(), 'plan': plan.take(), 'sp': sp.take(), 'done': node.done}))
    try:
        node.destroy_node()
        rclpy.shutdown(context=ctx)
    except Exception:
        pass

"""What the voice commander watches while a task runs: the RUN line on the terminal, the narration (the robot
says when it moves around the person and when it is back on the task), the rates of the task's topics
(voice/health.py), the TCP lost far from the task and the world state (voice/world_state.py)."""

import json
import math
import time
from typing import Dict, Tuple

import numpy as np
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, Float64MultiArray, String, UInt32

from franka_msgs.msg import MpcDiagnostics
from franka_experiments.voice import health
from franka_experiments.voice import world_state as ws
from franka_experiments.voice.narrator import AvoidanceNarrator, NarratorConfig
from franka_experiments.voice.terminal import TERM
from franka_experiments.voice.vocabulary import PHRASES


class RunMonitor:
    """node: the VoiceCommander (subscriptions, timers, topic list); p: its parameters; supervisor: the launches'
    state; say(text, ...) / speaking(): the speakers; robot: RobotLayer (joint states); arm: ArmChecks (TCP)."""

    def __init__(self, node, p, supervisor, say, speaking, robot, arm):
        self.node, self.p, self.supervisor, self.say, self.speaking = node, p, supervisor, say, speaking
        self.robot, self.arm = robot, arm
        # RUN line every status_period_s while the task runs: the task and safety topics
        self.run: Dict[str, Tuple[float, object]] = {}
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        def keep(key, value=lambda m: m.data):
            return lambda m: self.run.__setitem__(key, (time.monotonic(), value(m)))
        self.node.create_subscription(String, '/task/phase', keep('phase'), latched)
        self.node.create_subscription(UInt32, '/task/cycle', keep('cycle'), latched)
        self.node.create_subscription(Float64MultiArray, '/task/clock', keep('clock'), 10)
        self.node.create_subscription(Float32, '/human/robot_distance', keep('human'), 10)
        self.node.create_subscription(PoseStamped, '/task/reference', keep(
            'reference', lambda m: (m.pose.position.x, m.pose.position.y, m.pose.position.z)), 10)
        self.node.create_subscription(Float64MultiArray, '/NS_1/cbf_status', keep('cbf'), 10)
        self.node.create_subscription(MpcDiagnostics, '/mpc/diagnostics', keep(
            'mpc', lambda m: (m.solved, m.fallback, m.solve_time_ms, m.human_binding)), 10)
        # Narration (3/12/2026, voice/narrator.py): the robot says when it moves
        # around the person and when it is back on the task
        self.narrator = None
        if self.p['narrate']:
            self.narrator = AvoidanceNarrator(NarratorConfig(
                near_m=float(self.p['narrate_near_m']), err_on_m=float(self.p['narrate_err_on_m']),
                err_off_m=float(self.p['narrate_err_off_m']), sdot_on=float(self.p['narrate_sdot_on']),
                sdot_off=float(self.p['narrate_sdot_off']), on_s=float(self.p['narrate_on_s']),
                off_s=float(self.p['narrate_off_s']), wait_s=float(self.p['narrate_wait_s']),
                cooldown_s=float(self.p['narrate_cooldown_s'])))
            self.node.create_timer(0.1, self.narrate_tick)
        if float(self.p['status_period_s']) > 0.0:
            self.node.create_timer(float(self.p['status_period_s']), self.status_line)
        # Rates of the running task's topics (voice/health.py, 27/11/2026): one table
        # health_settle_s after the start, then only the rows that change state
        self.health = health
        self.rates = health.RateWindow(3.0)
        self.rate_subs = {}
        self.health_state = {'spawn': None, 'reported': False, 'status': {}, 'last': 0.0,
                              'off_since': None, 'lost_said': False}
        if float(self.p['health_period_s']) > 0.0:
            self.node.create_timer(1.0, self.health_tick)
        # World state (11/12/2026, voice/world_state.py): observer only, for the logs and the bag
        self.world = ws.WorldState()
        self.world_pub = self.node.create_publisher(String, '/franka/world_state', 10)
        self.node.create_timer(0.1, self.world_tick)

    def _fresh(self, key, now, max_age=0.5):
        """The last value of a run topic, None if older than max_age."""
        item = self.run.get(key)
        return item[1] if item is not None and now - item[0] <= max_age else None

    def narrate_tick(self):
        """10 Hz: feed the narrator with the task, distance and MPC topics (fresh ones only)
        and say what it returns. A start or waiting phrase that would wait behind another
        one is dropped (late, it would describe what is over); "back to my task" queues."""
        sup, narrator = self.supervisor, self.narrator
        if sup.state != 'running' or sup.kind != 'task' or sup.paused:
            narrator.reset()
            return
        now = time.monotonic()
        clock, human, mpc = self._fresh('clock', now), self._fresh('human', now), self._fresh('mpc', now)
        s_dot = ee_err = None
        if clock is not None and len(clock) >= 3:
            s_dot, ee_err = float(clock[1]), float(clock[2])
        phase = self.run.get('phase')
        if phase is not None and phase[1] == 'STARTUP_RAMP':
            # the clock is held at 0 by design during the start ramp: not a wait for the person
            # (3/12 robot run: "I see you" 0.5 s after the start, person at 0.70 m)
            s_dot = None
        key = narrator.update(now, human_m=None if human is None else float(human),
                              s_dot=s_dot, ee_err=ee_err,
                              binding=None if mpc is None else int(mpc[3]))
        if key is None:
            return
        TERM.info(f'narration: {key} (human {human if human is not None else float("nan"):.2f} m, '
                  f'clock {s_dot if s_dot is not None else float("nan"):.2f}, '
                  f'err {(ee_err or 0.0) * 1e3:.0f} mm, '
                  f'mpc rows bound {mpc[3] if mpc is not None else "-"})')
        if key != 'avoid_end' and self.speaking():
            return
        self.say(PHRASES[key])

    def world_tick(self):
        """10 Hz: /kuka/world_state on a change and every second. Observer only: an error here never reaches the
        voice."""
        try:
            sup, robot, now = self.supervisor, self.robot, time.monotonic()
            human, cbf = self._fresh('human', now), self._fresh('cbf', now)
            human_m = None if human is None or not math.isfinite(human) else float(human)
            raw = {'robot': ws.robot_of(robot.ready(), robot.activator_status),
                   'control': ws.control_of(sup.state, sup.kind, sup.robot_mode),
                   'task': ws.task_of(sup.state, sup.kind, sup.paused, self.health_state['lost_said']),
                   'person': ws.person_of(human_m, float(self.p['narrate_near_m'])),
                   'safety': ws.safety_of(self.narrator is not None and self.narrator.avoiding,
                                          None if cbf is None else [float(v) for v in cbf])}
            stop = robot.stop_reason
            extra = {'human_m': None if human_m is None else round(human_m, 3),
                     'last_stop': '' if stop is None else stop['key']}
            msg = self.world.update(now, raw, extra)
            if msg is not None:
                self.world_pub.publish(String(data=json.dumps(msg)))
        except Exception as exc:  # noqa: BLE001
            self.node.get_logger().warn(f'world state: {exc!r}', throttle_duration_sec=10.0)

    def status_line(self):
        sup = self.supervisor
        if sup.state != 'running' or sup.kind != 'task':
            return
        TERM.run(time.monotonic() - sup._spawn_t, self.run, sup.paused)

    def watch_task_error(self, st):
        """The TCP far from the task with nobody near, for task_lost_s: said once (27/11/2026, the
        circle's folded trap). Only a warning: the operator decides (stop, end, work)."""
        lost_m, lost_s = float(self.p['task_lost_m']), float(self.p['task_lost_s'])
        ref, js = self.run.get('reference'), self.robot.js
        now = time.monotonic()
        if lost_s <= 0.0 or ref is None or js is None or self.arm.task_start is None \
                or now - ref[0] > 0.5 or now - js[0] > 0.5:
            st['off_since'] = None
            return
        err = float(np.linalg.norm(np.asarray(ref[1]) - self.arm.task_start._tcp(np.asarray(js[1]))[0]))
        human = self.run.get('human')
        near = human is not None and now - human[0] < 1.0 and np.isfinite(human[1]) \
            and human[1] < float(self.p['task_lost_person_m'])
        if err < 0.5 * lost_m:
            if st['lost_said']:
                TERM.info(f'task: back on the path ({err * 100:.0f} cm)')
            st['off_since'], st['lost_said'] = None, False
            return
        if err < lost_m or near:
            st['off_since'] = None
            return
        st['off_since'] = st['off_since'] or now
        if not st['lost_said'] and now - st['off_since'] >= lost_s:
            st['lost_said'] = True
            TERM.error(f'task: TCP {err * 100:.0f} cm off the task for {lost_s:g} s with nobody '
                       'near: the arm may be trapped (say "franka stop", then "franka work")')
            self.say(PHRASES['task_lost'], interrupt=True)

    def health_tick(self):
        sup, h, st = self.supervisor, self.health, self.health_state
        if sup.state != 'running' or sup.kind != 'task' or sup.paused:
            st['spawn'] = None
            return
        if st['spawn'] != sup._spawn_t:          # a new task: a new table
            st.update(spawn=sup._spawn_t, reported=False, status={}, last=0.0, off_since=None,
                      lost_said=False)
        self.watch_task_error(st)
        specs = h.rate_specs(sup.args, float(self.p['camera_fps']))
        types = None
        for spec in specs:
            for topic in spec.topics:
                if topic in self.rate_subs:
                    continue
                if types is None:
                    types = dict(self.node.get_topic_names_and_types())
                if topic not in types:
                    continue
                try:
                    from rosidl_runtime_py.utilities import get_message
                    msg_type = get_message(types[topic][0])
                except Exception:  # noqa: BLE001
                    continue
                window = self.rates
                self.rate_subs[topic] = self.node.create_subscription(
                    msg_type, topic, lambda _m, t=topic: window.add(t, time.monotonic()),
                    QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT), raw=True)
        now = time.monotonic()
        elapsed = now - sup._spawn_t
        if elapsed < float(self.p['health_settle_s']):
            return
        existing = types.keys() if types is not None else dict(self.node.get_topic_names_and_types()).keys()
        results = [h.judge(spec, self.rates, now, existing) for spec in specs]
        if not st['reported']:
            st['reported'] = True
            st['last'] = now
            st['status'] = {r.spec.name: r.status for r in results}
            text = h.rates_report(results, f'rates {elapsed:.0f} s after the start')
            if any(r.status != h.OK for r in results):
                text += '\n  PC: ' + h.measure_load(0.3).line()
            TERM.block(text)
            problem = h.spoken_problem(results)
            if problem:
                self.say(PHRASES['health_problem'].format(text=problem))
            return
        if now - st['last'] < float(self.p['health_period_s']):
            return
        st['last'] = now
        changed = [r for r in results if st['status'].get(r.spec.name) != r.status]
        for r in changed:
            before = st['status'].get(r.spec.name, '?')
            st['status'][r.spec.name] = r.status
            line = f'rates: {r.row().strip()} (was {before})'
            (TERM.info if r.status == h.OK else TERM.error)(line)
        new_fail = [r for r in changed if r.status == h.FAIL]
        if new_fail:
            TERM.error('rates: PC ' + h.measure_load(0.3).line())
            self.say(PHRASES['health_problem'].format(text=h.spoken_problem(new_fail)))

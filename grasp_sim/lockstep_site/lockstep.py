"""Lockstep mode of the FR3 twin (10/12/2026, the user: "the same run must give the same result on the lab PC and on the laptop").

Why. The free-running twin: MuJoCo advances /clock on its own; tracker, grasp node, brain and planner take the frames at the speed
of the PC. How many frames each node sees per simulated second, the order in which messages of different topics arrive, the
worker threads (grasp node, IK) finishing before or after a decision: all depend on the machine and its load (lab RTF ~0.7 with 4
twins, laptop 0.49-0.6). One different grasp choice and the trial diverges: the same seed gave 77 % held in the lab, 61 % here.

What. A conservative discrete-event synchronisation of the ROS processes (Chandy & Misra 1979; R. M. Fujimoto, Parallel and
Distributed Simulation Systems, Wiley 2000: no process runs ahead of a time its inputs may still change):
  - the master (mujoco_world, LOCKSTEP_ROLE=master) steps the physics, publishes the step's data (joint states, cameras, tf),
    waits until every participant subscription has it, then publishes /clock T;
  - a participant node (any rclpy node with use_sim_time in a process started with GRASP_SIM_LOCKSTEP=1; patched by
    sitecustomize.py at the import of rclpy.node) does not run a subscription callback when its message arrives: it queues it.
    At clock T it runs, in a fixed order (topic name, subscription, arrival), exactly the messages published before T (the
    master's up to step T, the other processes' up to their tick T-1: the publishers' counts in shared memory say how many),
    then its timers due at T (creation order; the rclpy timers are replaced by tick-driven ones);
  - the master publishes the next step only when every process has finished tick T and every message published meanwhile has
    reached all its participant subscriptions (sent x subscriptions == received, counts in /dev/shm/lockstep_<domain>).
  So each node sees the same messages, in the same order, at the same simulated time on any PC; a node's processing time only
  slows the twin. The nodes' worker threads run inside the tick in this mode (they check lockstep.ON).
Not synchronised (handled at once, not counted): /clock, /rosout, /parameter_events, /tf_static, /robot_description.
Startup: the master holds the clock at 0 until LOCKSTEP_PROCS processes run and nothing moves for 2 s, then the counts start
(epoch 1). A wait over LOCKSTEP_TIMEOUT_S (default 20 s) is logged and the step goes on (then the run is no longer exact).
"""
import json
import os
import sys
import threading
import time
from collections import deque

import numpy as np

ON = os.environ.get('GRASP_SIM_LOCKSTEP', '0') == '1'
MASTER = os.environ.get('LOCKSTEP_ROLE', '') == 'master'
DIR = f"/dev/shm/lockstep_{os.environ.get('ROS_DOMAIN_ID', '0')}"
SKIP = {'/clock', '/rosout', '/parameter_events', '/tf_static', '/robot_description'}
TIMEOUT_S = float(os.environ.get('LOCKSTEP_TIMEOUT_S', '120'))
# 11/12/2026 (the user: "is it as fast as the PC allows?"): the message limit of each topic at each tick read with numpy from the
# ring (one slice per process) and the topic -> index of each table cached; the same numbers as the loop (checked), ~60 us less per
# topic per tick in every node. 0 = the loop as before
FAST = (os.environ.get('LOCKSTEP_FAST') or os.environ.get('GRASP_SIM_LOCKSTEP_FAST', '0')) == '1'   # GRASP_SIM_*: passed by simula.py
# 11/12/2026 (the user: "as fast as the PC allows"): PIPELINED lockstep. The master computes the physics step T+1 while the nodes run
# tick T (before, each waited for the other: ~2.6 ms of physics + ~3 ms of the nodes per simulated ms). The price: the master
# applies the nodes' messages one tick later (its own subscriptions queued like a node's, taken at the next step up to the nodes'
# tick T-1): the robot's commands reach the physics 1 ms later. Still exact (the same run on any PC), not the same runs as without.
PIPE = (os.environ.get('LOCKSTEP_PIPE') or os.environ.get('GRASP_SIM_LOCKSTEP_PIPE', '0')) == '1'
MAXT, HIST, H = 128, 32, 16
V_TABLE, T_DONE, EPOCH_ACK, REG, IS_MASTER, EPOCH, START_MS, PID = range(8)
O_SENT, O_RECV, O_RING = H, H + MAXT, H + 2 * MAXT
ENTRY = 1 + MAXT
SIZE = O_RING + HIST * ENTRY

P = None   # the process state (_Proc)
_JOB = threading.local()   # .buf: the publications of a running Job (its own thread)


def _alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


class _Proc:
    """This process's counters in shared memory: header, sent / received per topic (since the epoch), ring of the sent counts at
    the end of each tick (the master: before each clock)."""

    def __init__(self):
        os.makedirs(DIR, exist_ok=True)
        self.pid = os.getpid()
        self.name = 'master' if MASTER else str(self.pid)
        self.path = os.path.join(DIR, self.name + '.bin')
        self.mm = np.memmap(self.path, dtype=np.int64, mode='w+', shape=(SIZE,))
        self.mm[:] = 0
        self.mm[T_DONE], self.mm[START_MS], self.mm[IS_MASTER], self.mm[PID] = -1, int(time.time() * 1e3), int(MASTER), self.pid
        for k in range(HIST):
            self.mm[O_RING + k * ENTRY] = -1
        self.ring_n = 0
        self.topics, self.subs = {}, {}
        self.lock = threading.RLock()
        self.counting, self.epoch = False, 0
        self.records = []        # every queued subscription of the participant nodes of this process
        self.master_records = [] # the master's own queued subscriptions (PIPE)
        self.nodes = {}          # id(node) -> _NodeState
        self.peers = _Peers(self)
        self.version = 0

    def idx(self, topic):
        i = self.topics.get(topic)
        if i is None:
            with self.lock:
                i = self.topics.setdefault(topic, len(self.topics))
                if i >= MAXT:
                    raise RuntimeError(f'lockstep: more than {MAXT} topics in one process')
                self.write_table()
        return i

    def write_table(self):
        with self.lock:
            self.version += 1
            tmp = os.path.join(DIR, f'.{self.name}.json.tmp')
            with open(tmp, 'w') as f:
                json.dump({'v': self.version, 'topics': sorted(self.topics, key=self.topics.get), 'subs': self.subs,
                           'who': os.path.basename(sys.argv[0]) if sys.argv and sys.argv[0] else self.name}, f)
            os.replace(tmp, os.path.join(DIR, self.name + '.json'))
            self.mm[V_TABLE] = self.version

    def add_sub(self, topic):
        with self.lock:
            self.idx(topic)
            self.subs[topic] = self.subs.get(topic, 0) + 1
            self.write_table()

    def count_sent(self, i):
        if self.counting:
            self.mm[O_SENT + i] += 1

    def count_recv(self, i):
        if self.counting:
            self.mm[O_RECV + i] += 1

    def start_epoch(self, e):
        with self.lock:
            if self.epoch == e:
                return
            self.mm[O_SENT:O_SENT + MAXT] = 0
            self.mm[O_RECV:O_RECV + MAXT] = 0
            for k in range(HIST):
                self.mm[O_RING + k * ENTRY] = -1
            for r in self.records:
                r.n = 0
                r.q = deque((0, m) for _, m in r.q)   # what came before the epoch: always due
            self.counting, self.epoch = True, e
            self.mm[EPOCH_ACK] = e

    def mark(self, tick):
        """Ring entry: the sent counts as of now, for tick (the master: published before clock tick; a node: up to its tick)."""
        with self.lock:
            k = self.ring_n % HIST
            last = O_RING + ((self.ring_n - 1) % HIST) * ENTRY
            if self.ring_n and self.mm[last] == tick:
                k = (self.ring_n - 1) % HIST
            else:
                self.ring_n += 1
            o = O_RING + k * ENTRY
            self.mm[o] = -1
            self.mm[o + 1:o + 1 + MAXT] = self.mm[O_SENT:O_SENT + MAXT]
            self.mm[o] = tick


class _Peers:
    """The other processes' shared memory (and this one's), their topic tables, mapped onto one global topic list."""
    _limit_fast = None   # set below (module function)

    def __init__(self, me):
        self.me, self.files, self.t_list = me, {}, 0.0
        self.glob, self.maps, self.subs_g, self.versions = {}, {}, None, {}
        self.index = {}   # (process, table version) -> {topic: index} (FAST)

    def refresh(self, force=False):
        now = time.monotonic()
        if not force and now - self.t_list < 0.5:
            return
        self.t_list = now
        try:
            names = [f[:-4] for f in os.listdir(DIR) if f.endswith('.bin')]
        except OSError:
            return
        for n in names:
            if n in self.files:
                continue
            try:
                mm = np.memmap(os.path.join(DIR, n + '.bin'), dtype=np.int64, mode='r', shape=(SIZE,))
            except (OSError, ValueError):
                continue
            self.files[n] = mm
        for n in list(self.files):
            mm = self.files[n]
            if n not in names or (n != self.me.name and not _alive(int(mm[PID]))):
                del self.files[n]
                self.maps.pop(n, None)
                self.versions.pop(n, None)

    def live(self, start_ms=None):
        """{name: mm} of the registered processes (and the master), started after start_ms when given."""
        return {n: mm for n, mm in self.files.items()
                if (mm[REG] or mm[IS_MASTER]) and (start_ms is None or mm[START_MS] >= start_ms)}

    def table(self, n):
        mm = self.files[n]
        v = int(mm[V_TABLE])
        if self.versions.get(n) != v:
            try:
                with open(os.path.join(DIR, n + '.json')) as f:
                    t = json.load(f)
            except (OSError, ValueError):
                return None
            self.versions[n] = v
            self.maps[n] = t
            self.subs_g = None
        return self.maps.get(n)

    def limit(self, topic, tick, start_ms=None):
        """How many messages of topic the subscriptions may take at tick: the master's sent before clock tick, the other
        processes' (this one too) sent up to their tick - 1."""
        tot = 0
        if FAST:
            return self._limit_fast(topic, tick, start_ms)
        for n, mm in self.live(start_ms).items():
            t = self.table(n)
            if t is None or topic not in t['topics']:
                continue
            i = t['topics'].index(topic)
            bound = tick if mm[IS_MASTER] else tick - 1
            best, val = -1, 0
            for k in range(HIST):
                o = O_RING + k * ENTRY
                tk = int(mm[o])
                if best < tk <= bound:
                    v = int(mm[o + 1 + i])
                    if int(mm[o]) == tk:
                        best, val = tk, v
            tot += val
        return tot


def _limit_fast(self, topic, tick, start_ms=None):
    """_Peers.limit with numpy: per process the ring's ticks in one read, the newest tick <= bound, its count of topic; the
    entry re-read after (a writer marks it -1 while it copies): a torn entry -> the loop, as limit."""
    tot = 0
    for n, mm in self.live(start_ms).items():
        t = self.table(n)
        if t is None:
            continue
        ix = self.index.get((n, self.versions.get(n)))
        if ix is None:
            ix = self.index[(n, self.versions.get(n))] = {name: k for k, name in enumerate(t['topics'])}
        i = ix.get(topic)
        if i is None:
            continue
        bound = tick if mm[IS_MASTER] else tick - 1
        ticks = np.asarray(mm[O_RING:O_RING + HIST * ENTRY:ENTRY])
        ok = (ticks >= 0) & (ticks <= bound)
        if not ok.any():
            continue
        k = int(np.argmax(np.where(ok, ticks, -1)))
        tk = int(ticks[k])
        o = O_RING + k * ENTRY
        v = int(mm[o + 1 + i])
        if int(mm[o]) != tk:   # torn: the slow way for this process
            best, val = -1, 0
            for kk in range(HIST):
                oo = O_RING + kk * ENTRY
                t2 = int(mm[oo])
                if best < t2 <= bound:
                    v2 = int(mm[oo + 1 + i])
                    if int(mm[oo]) == t2:
                        best, val = t2, v2
            v = val
        tot += v
    return tot


_Peers._limit_fast = _limit_fast


class _NodeState:
    def __init__(self, node):
        self.node, self.records, self.timers = node, [], []
        self.registered, self.t_done = False, -1


class _Record:
    """A participant subscription: its queue of (number since the epoch, message)."""
    _k = 0

    def __init__(self, topic, cb, st):
        self.topic, self.cb, self.st, self.q, self.n = topic, cb, st, deque(), 0
        _Record._k += 1
        self.order = _Record._k


class _FakeTimer:
    """A timer of the node's ROS clock, fired by the tick (lockstep): first at creation + period, then every period."""

    def __init__(self, node, period_s, cb):
        self.node, self.callback = node, cb
        self.timer_period_ns = int(round(period_s * 1e9))
        self._next = node.get_clock().now().nanoseconds + self.timer_period_ns
        self._last = None
        self._canceled = False
        self.clock = node.get_clock()

    def cancel(self):
        self._canceled = True

    def reset(self):
        self._canceled = False
        self._next = self.node.get_clock().now().nanoseconds + self.timer_period_ns

    def is_canceled(self):
        return self._canceled

    def destroy(self):
        self._canceled = True

    def is_ready(self):
        return not self._canceled and self.node.get_clock().now().nanoseconds >= self._next

    def time_until_next_call(self):
        return None if self._canceled else max(0, self._next - self.node.get_clock().now().nanoseconds)

    def time_since_last_call(self):
        n = self.node.get_clock().now().nanoseconds
        return n - (self._last if self._last is not None else self._next - self.timer_period_ns)

    @property
    def handle(self):
        return None


def _state(node):
    st = P.nodes.get(id(node))
    if st is None:
        st = P.nodes[id(node)] = _NodeState(node)
    return st


def _resolve(node, topic):
    try:
        return node.resolve_topic_name(topic)
    except Exception:  # noqa: BLE001
        return topic if topic.startswith('/') else '/' + topic


def _enqueue(r, msg):
    with P.lock:
        if P.counting:
            r.n += 1
            P.count_recv(P.idx(r.topic))
            r.q.append((r.n, msg))
        else:
            r.q.append((0, msg))


def _register(st):
    st.registered = True
    for r in st.records:
        P.add_sub(r.topic)
    P.mm[REG] = 1


def _master_epoch():
    mm = P.peers.files.get('master')
    if mm is None:
        P.peers.refresh(force=True)
        mm = P.peers.files.get('master')
    return 0 if mm is None else int(mm[EPOCH])


def _tick(node, msg):
    st = _state(node)
    T = int(msg.clock.sec) * 1_000_000_000 + int(msg.clock.nanosec)
    if not st.registered:
        _register(st)
    P.peers.refresh()
    e = _master_epoch()
    if e and e != P.epoch:
        P.start_epoch(e)
    if not P.counting:
        # before the epoch (clock held at 0): what came at the start, at once
        for r in sorted(st.records, key=lambda r: (r.topic, r.order)):
            while r.q:
                _, m = r.q.popleft()
                r.cb(m)
        st.t_done = max(st.t_done, T)
        _done()
        return
    if T <= st.t_done:
        _done()
        return
    start = int(P.peers.files['master'][START_MS]) - 600_000 if 'master' in P.peers.files else None
    lim = {}
    held = getattr(node, '_ls_job_busy', False)   # a Job of this node is running: its inputs wait (they are its snapshot)
    for r in ([] if held else sorted(st.records, key=lambda r: (r.topic, r.order))):
        if not r.q:
            continue
        if r.topic not in lim:
            lim[r.topic] = P.peers.limit(r.topic, T, start)
        L = lim[r.topic]
        while r.q and r.q[0][0] <= L:
            _, m = r.q.popleft()
            r.cb(m)
    for tm in list(st.timers):
        if tm._canceled or T < tm._next:
            continue
        tm._last = T
        tm._next += tm.timer_period_ns * max(1, (T - tm._next) // tm.timer_period_ns + 1)
        tm.callback()
    st.t_done = T
    P.mark(T)
    _done()


def _done():
    vals = [s.t_done for s in P.nodes.values() if s.registered]
    if vals:
        P.mm[T_DONE] = min(vals)


# ---------------------------------------------------------------- the patch of rclpy (sitecustomize, at the import of rclpy.node)
def install(node_module):
    global P
    if not ON or P is not None:
        return
    P = _Proc()
    from rclpy.publisher import Publisher
    from rclpy.client import Client
    Node = node_module.Node
    o_pub, o_sub, o_timer, o_dtimer, o_srv, o_cli = (Node.create_publisher, Node.create_subscription, Node.create_timer,
                                                       Node.destroy_timer, Node.create_service, Node.create_client)
    o_publish, o_call = Publisher.publish, Client.call_async

    def create_publisher(self, msg_type, topic, qos_profile, **kw):
        pub = o_pub(self, msg_type, topic, qos_profile, **kw)
        name = _resolve(self, topic)
        if name not in SKIP:
            pub._ls_i = P.idx(name)
        return pub

    def publish(self, msg):
        buf = getattr(_JOB, 'buf', None)
        if buf is not None:   # a background job (Job): published at its due tick, from the node's thread
            buf.append((self, msg))
            return None
        i = getattr(self, '_ls_i', None)
        if i is not None:
            P.count_sent(i)   # before: a subscriber never counts more than was sent
        return o_publish(self, msg)

    def create_subscription(self, msg_type, topic, callback, qos_profile, **kw):
        name = _resolve(self, topic)
        if name == '/clock':
            if MASTER:
                return o_sub(self, msg_type, topic, callback, qos_profile, **kw)

            def on_clock(m, _cb=callback, _node=self):
                _cb(m)
                _tick(_node, m)
            return o_sub(self, msg_type, topic, on_clock, qos_profile, **kw)
        if name in SKIP:
            return o_sub(self, msg_type, topic, callback, qos_profile, **kw)
        if MASTER and PIPE:
            P.idx(name)
            P.add_sub(name)
            r = _Record(name, callback, None)
            P.records.append(r)
            P.master_records.append(r)
            return o_sub(self, msg_type, topic, lambda m, _r=r: _enqueue(_r, m), qos_profile, **kw)
        if MASTER:
            i = P.idx(name)
            P.add_sub(name)

            def counted(m, _cb=callback, _i=i):
                _cb(m)
                P.count_recv(_i)   # after: the master steps only when its own callbacks are done
            return o_sub(self, msg_type, topic, counted, qos_profile, **kw)
        st = _state(self)
        r = _Record(name, callback, st)
        st.records.append(r)
        P.records.append(r)
        if st.registered:
            P.add_sub(name)
        return o_sub(self, msg_type, topic, lambda m, _r=r: _enqueue(_r, m), qos_profile, **kw)

    def create_timer(self, timer_period_sec, callback, callback_group=None, clock=None):
        if MASTER or (clock is not None and clock is not self.get_clock()) or not _uses_sim_time(self):
            return o_timer(self, timer_period_sec, callback, callback_group, clock)
        t = _FakeTimer(self, timer_period_sec, callback)
        _state(self).timers.append(t)
        return t

    def destroy_timer(self, timer):
        if isinstance(timer, _FakeTimer):
            timer.cancel()
            st = _state(self)
            if timer in st.timers:
                st.timers.remove(timer)
            return True
        return o_dtimer(self, timer)

    def create_service(self, srv_type, srv_name, callback, **kw):
        name = 'srv:' + _resolve(self, srv_name)
        if MASTER:
            return o_srv(self, srv_type, srv_name, callback, **kw)
        st = _state(self)
        r = _Record(name, lambda req, _cb=callback, _t=srv_type: _cb(req, _t.Response()), st)
        st.records.append(r)
        P.records.append(r)
        if st.registered:
            P.add_sub(name)

        def deferred(req, resp, _r=r):
            _enqueue(_r, req)   # run at the next tick; the answer now (the twin's callers do not read it)
            if hasattr(resp, 'success'):
                resp.success = True
            return resp
        return o_srv(self, srv_type, srv_name, deferred, **kw)

    def create_client(self, srv_type, srv_name, **kw):
        cli = o_cli(self, srv_type, srv_name, **kw)
        cli._ls_i = P.idx('srv:' + _resolve(self, srv_name))
        return cli

    def call_async(self, request):
        i = getattr(self, '_ls_i', None)
        if i is not None:
            P.count_sent(i)
        return o_call(self, request)

    Node.create_publisher, Node.create_subscription, Node.create_timer = create_publisher, create_subscription, create_timer
    Node.destroy_timer, Node.create_service, Node.create_client = destroy_timer, create_service, create_client
    Publisher.publish, Client.call_async = publish, call_async
    from rclpy.clock import Clock
    from rclpy.time import Time
    o_now = Clock.now

    def now(self):
        t0 = getattr(_JOB, 't0', None)
        if t0 is not None:
            return Time(nanoseconds=t0, clock_type=self.clock_type)
        return o_now(self)
    Clock.now = now
    _seed()


def _uses_sim_time(node):
    try:
        return bool(node.get_parameter('use_sim_time').value)
    except Exception:  # noqa: BLE001
        return False


def _seed():
    """The same random numbers on every run (numpy / random global generators; torch where the node imports it)."""
    import random
    random.seed(0)
    np.random.seed(0)


def seed_torch():
    import torch
    torch.manual_seed(0)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(0)
    torch.backends.cudnn.benchmark = False
    torch.backends.cudnn.deterministic = True
    # CUDA kernels with atomics (index_add, scatter_add, ...) differ run to run: the deterministic ones, a warning where none
    os.environ.setdefault('CUBLAS_WORKSPACE_CONFIG', ':4096:8')
    torch.use_deterministic_algorithms(True, warn_only=True)


# ---------------------------------------------------------------- master side (mujoco_world)
class Master:
    def __init__(self, node, publish_clock):
        if P is None:
            raise RuntimeError('lockstep: rclpy was not patched (sitecustomize not on PYTHONPATH?)')
        self.node, self.pub_clock = node, publish_clock
        self.nprocs = int(os.environ.get('LOCKSTEP_PROCS', '1'))
        self.start_ms = int(P.mm[START_MS]) - 600_000
        self.timeouts, self.waits = 0, 0
        self.wait_s = 0.0
        self.wait_data_s, self.wait_tick_s, self.last = 0.0, 0.0, {}   # where the time goes; who finishes the tick last
        self.warned = set()
        self._cache_key, self._map = None, None
        # stale files of dead processes of an earlier run in this domain
        for f in os.listdir(DIR):
            if f.endswith('.bin') and f[:-4].isdigit() and not _alive(int(f[:-4])):
                for ext in ('.bin', '.json'):
                    try:
                        os.remove(os.path.join(DIR, f[:-4] + ext))
                    except OSError:
                        pass

    def log(self, s):
        self.node.get_logger().info('lockstep: ' + s)

    def _peers(self):
        return {n: mm for n, mm in P.peers.live(self.start_ms).items() if n != 'master'}

    def _global(self):
        """Global topic list and, per process, its local -> global index map and subscriptions."""
        names = sorted(P.peers.live(self.start_ms))
        key = tuple((n, int(P.peers.files[n][V_TABLE])) for n in names)
        if key == self._cache_key and self._map is not None:
            return self._map
        topics, maps, subs = {}, {}, {}
        for n in names:
            t = P.peers.table(n)
            if t is None:
                continue
            m = []
            for name in t['topics']:
                m.append(topics.setdefault(name, len(topics)))
            maps[n] = np.array(m, int)
            for name, k in t['subs'].items():
                subs[name] = subs.get(name, 0) + k
        sub_arr = np.zeros(len(topics), np.int64)
        for name, k in subs.items():
            sub_arr[topics[name]] = k
        self._cache_key, self._map = key, (topics, maps, sub_arr)
        return self._map

    def counts(self):
        topics, maps, subs = self._global()
        sent, recv = np.zeros(len(topics), np.int64), np.zeros(len(topics), np.int64)
        for n, m in maps.items():
            mm = P.peers.files.get(n)
            if mm is None or not len(m):
                continue
            k = len(m)
            np.add.at(sent, m, mm[O_SENT:O_SENT + k])
            np.add.at(recv, m, mm[O_RECV:O_RECV + k])
        return topics, sent * subs, recv

    def matched(self):
        topics, exp, recv = self.counts()
        short = recv < exp
        over = recv > exp
        if over.any():
            for name, i in topics.items():
                if over[i] and name not in self.warned:
                    self.warned.add(name)
                    self.log(f'{name}: received more than sent x subscriptions (a publisher outside the lockstep?)')
        return not short.any()

    def all_done(self, T):
        return all(int(mm[T_DONE]) >= T for mm in self._peers().values())

    def _wait(self, cond, what, republish=None):
        t0 = time.monotonic()
        last_pub = prev = t0
        while not cond():
            now = time.monotonic()
            if now - prev > 1.0:   # 21/12: the container was frozen (a KUKA run on this PC, docker pause): that time does not count
                t0 += now - prev
            prev = now
            if republish is not None and now - last_pub > 0.02:
                republish()   # /clock is best effort: a lost tick is sent again (a node runs a tick once)
                last_pub = now
            if now - t0 > TIMEOUT_S:
                self.timeouts += 1
                topics, exp, recv = self.counts()
                miss = {n: f'{int(recv[i])}/{int(exp[i])}' for n, i in topics.items() if recv[i] < exp[i]}
                late = {n: int(mm[T_DONE]) for n, mm in self._peers().items()}
                self.log(f'TIMEOUT {TIMEOUT_S:.0f} s waiting {what}: missing {miss}, ticks done {late} (run no longer exact)')
                P.peers.refresh(force=True)
                return False
            P.peers.refresh()
            time.sleep(0.00002)
        self.wait_s += time.monotonic() - t0
        return True

    def startup(self):
        """Clock held at 0 until LOCKSTEP_PROCS processes tick and nothing moves for 2 s; then epoch 1 (the counts start)."""
        self.log(f'waiting for {self.nprocs} processes')
        t0, stable_t, sig = time.monotonic(), None, None
        while True:
            self.pub_clock(0)
            P.peers.refresh(force=True)
            peers = self._peers()
            ready = len(peers) >= self.nprocs and all(int(mm[T_DONE]) >= 0 for mm in peers.values())
            s = (tuple(sorted(peers)), tuple(int(mm[V_TABLE]) for _, mm in sorted(peers.items())))
            if ready and s == sig:
                if time.monotonic() - stable_t >= 2.0:
                    break
            else:
                sig, stable_t = s, time.monotonic()
            if time.monotonic() - t0 > 600.0:
                self.log(f'only {len(peers)} of {self.nprocs} processes after 600 s: starting anyway')
                break
            time.sleep(0.05)
        P.start_epoch(1)
        P.mm[EPOCH] = 1
        self._wait(lambda: all(int(mm[EPOCH_ACK]) == 1 for mm in self._peers().values()), 'the epoch',
                   republish=lambda: self.pub_clock(0))
        self.log(f'{len(self._peers())} processes in lockstep: ' + ', '.join(sorted(self._peers())))

    def step(self, T, publish_clock):
        """After the step's data: all delivered, clock T, all processes done with T and their messages delivered."""
        P.mark(T)
        t0 = time.monotonic()
        self._wait(self.matched, f'the data of {T * 1e-9:.3f} s')
        t1 = time.monotonic()
        publish_clock()
        pending = set(self._peers())

        def done():
            for n, mm in self._peers().items():
                if n in pending and int(mm[T_DONE]) >= T:
                    pending.discard(n)
                    if not pending:
                        self.last[n] = self.last.get(n, 0.0) + time.monotonic() - t1
            return not pending and self.matched()
        self._wait(done, f'the tick {T * 1e-9:.3f} s', republish=publish_clock)
        self.wait_data_s += t1 - t0
        self.wait_tick_s += time.monotonic() - t1
        self.waits += 1

    def apply(self, T_last):
        """PIPE, before the physics step: the master's queued messages the nodes published up to their tick before T_last (all
        delivered: step_pipe waited for that tick), in the nodes' order (topic, subscription, arrival)."""
        for r in sorted(P.master_records, key=lambda r: (r.topic, r.order)):
            if not r.q:
                continue
            L = P.peers.limit(r.topic, T_last, self.start_ms)
            while r.q and r.q[0][0] <= L:
                _, m = r.q.popleft()
                r.cb(m)

    def step_pipe(self, T, publish_clock):
        """PIPE, after the step's data: every process done with the PREVIOUS clock and everything delivered, then clock T (the
        nodes run tick T while the master computes the next step)."""
        P.mark(T)
        t0 = time.monotonic()
        prev, prev_pub = getattr(self, '_prev', (None, None))

        def ready():
            if prev is not None:
                for n, mm in self._peers().items():
                    if int(mm[T_DONE]) < prev:
                        return False
            return self.matched()
        self._wait(ready, f'the tick {T * 1e-9:.3f} s (pipelined)', republish=prev_pub)
        publish_clock()
        self._prev = (T, publish_clock)
        self.wait_tick_s += time.monotonic() - t0
        self.waits += 1

    def report(self):
        who = {}
        for n in self.last:
            t = P.peers.maps.get(n) or {}
            who[t.get('who', n)] = round(self.last[n], 1)
        s = (f'waits: data {self.wait_data_s:.1f} s, ticks {self.wait_tick_s:.1f} s; the last to finish a tick (s of waiting): '
             f'{dict(sorted(who.items(), key=lambda kv: -kv[1]))}, timeouts {self.timeouts}')
        self.wait_data_s = self.wait_tick_s = 0.0
        self.last = {}
        return s


class SimTime:
    """A stand-in for the time module in a node's own modules (lockstep): monotonic / perf_counter / time read the node's
    simulated clock, the rest is the real module. For nodes that use the wall clock in decisions (grasp node: the temporal
    memory's fallback stamp, the cut-frame run); their timing statistics then read 0."""

    def __init__(self, node):
        import time as _t
        self._t, self._node = _t, node

    def _now(self):
        return self._node.get_clock().now().nanoseconds * 1e-9

    def monotonic(self):
        return self._now()

    def perf_counter(self):
        return self._now()

    def time(self):
        return self._now()

    def __getattr__(self, name):
        return getattr(self._t, name)


def sim_time_in(node, *modules):
    """Every module of modules that imported time gets SimTime(node) instead (lockstep only)."""
    import types
    if not ON:
        return
    shim = SimTime(node)
    for m in modules:
        if isinstance(m, types.ModuleType) and getattr(m, 'time', None) is time:
            m.time = shim


class Job:
    """A node's long computation in lockstep with a FIXED latency in simulated time (10/12/2026, the grasp node: ~30-60 ms of
    GPU per cycle; inside the tick everything waited for it, the twin at 0.17 x real time). start(T): the function runs in a
    thread on the node's state as of tick T; until it is collected the node takes no messages (they queue: its inputs stay
    the snapshot of T) and what it publishes is held. collect(now) at the tick T + latency: waits for the thread if needed
    (the only wait: the result never depends on the PC's speed), then publishes, in order. The real node also publishes a
    cycle after its compute time; here that time is latency_s on any PC."""

    def __init__(self, node, latency_s):
        self.node, self.lat = node, int(round(latency_s * 1e9))
        self.thread, self.due, self.buf = None, None, []
        node._ls_job_busy = False

    @property
    def running(self):
        return self.thread is not None

    def start(self, fn):
        now = self.node.get_clock().now().nanoseconds
        self.buf, self.due = [], now + self.lat
        self.node._ls_job_busy = True

        def run(_fn=fn, _t0=now):
            _JOB.buf, _JOB.t0 = self.buf, _t0   # its clock stays at the start tick (rclpy Clock.now, patched in install)
            try:
                _fn()
            finally:
                _JOB.buf = _JOB.t0 = None
        self.thread = threading.Thread(target=run, daemon=True)
        self.thread.start()

    def collect(self):
        """At a tick: True when the job was due and is now published (the node takes messages again from the next tick)."""
        if self.thread is None or self.node.get_clock().now().nanoseconds < self.due:
            return False
        self.thread.join()
        self.thread = None
        for pub, msg in self.buf:
            pub.publish(msg)
        self.buf = []
        self.node._ls_job_busy = False
        return True

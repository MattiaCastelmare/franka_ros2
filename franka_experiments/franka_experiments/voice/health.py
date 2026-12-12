"""Quick health of the running pipeline: topic rates and the PC's load (27/11/2026).

The user: checks at the start, quick (not as complex as tesi_federico_urbini's preflight / health_check), that
also test the rates of the nodes (camera, controllers) and the CPU / GPU load. voice_commander uses it:
  - startup table: CPU, GPU, power, disk next to the other checks (pc_checks);
  - a few seconds after a task starts: one table of the rates of the topics this task must publish, then every
    period only the rows that change state (a node slowing down, a camera stalling, and when it is back).

Nominal rates on the FR3 (from kuka-thales 27/11/2026, rates of the FR3 chain): joint states 1 kHz on the robot
(franka/joint_states), 500 Hz on the twin (its publish_rate_hz), task reference 100, nominal commanders' q̈ 100,
MPC q̈ (fast re-solve) at mpc_fast_hz, MPC builds at mpc_build_hz, CBF at qp_rate_hz, τ_ff (qddot_to_torque) at
the rate of the q̈ it is given, camera 30, depth distances 30, tracker arm state ~29, person distances ~29.
WARN under `warn` (~85-90 % of nominal), FAIL under `fail` (~60 %): a WARN is printed, a FAIL also said.
Pure Python (psutil and nvidia-smi optional): tested without ROS.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

OK, WARN, FAIL = 'OK', 'WARN', 'FAIL'


@dataclass
class RateSpec:
    name: str
    topics: Tuple[str, ...]      # the first one that exists is measured (tracker: left_/right_ or plain)
    nominal: float               # [Hz]
    warn: float                  # [Hz] below: WARN
    fail: float                  # [Hz] below: FAIL


def _truthy(value) -> bool:
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def _float_arg(value, default: float) -> float:
    """A launch argument as a float; '' or missing = default."""
    try:
        return float(value) if value not in (None, '') else default
    except (TypeError, ValueError):
        return default


def rate_specs(args: Dict[str, str], camera_fps: float = 30.0, bag_fps: float = 30.0) -> List[RateSpec]:
    """What a task launched with these easy_torque args must publish, and how fast. In simulation the person
    comes from a recorded bag (bag_fps) and real_time_distance does not run (no depth camera)."""
    mode = str(args.get('mode', 'real')).lower()
    commander = str(args.get('commander', 'nominal')).lower()
    control_mode = str(args.get('control_mode', 'nominal')).lower()
    human = _truthy(args.get('human', 'false'))

    def spec(name, topics, nominal, warn=0.88, fail=0.6):
        topics = (topics,) if isinstance(topics, str) else tuple(topics)
        return RateSpec(name, topics, nominal, round(warn * nominal, 1), round(fail * nominal, 1))

    cbf = control_mode not in ('nominal', 'none', '')
    specs = [spec('joint states', '/NS_1/franka/joint_states', 1000.0 if mode == 'real' else 500.0),
             spec('task reference', '/task/reference', 100.0)]
    if commander == 'mpc':
        # The rates this launch sets (easy_torque mpc_fast_hz / mpc_build_hz; 9/12/2026: with mpc_build_hz:=25 for
        # 3 branches the 50 Hz expectation read 24 builds/s as 'too slow')
        fast_hz = _float_arg(args.get('mpc_fast_hz'), 250.0)
        build_hz = _float_arg(args.get('mpc_build_hz'), 50.0)
        specs += [spec('MPC command', '/NS_1/qddot_nom' if cbf else '/NS_1/qddot_safe', fast_hz, warn=0.85),
                  # 50 set, 40 measured on the robot (25-27/11): WARN under 38, FAIL under 25
                  spec('MPC builds', '/mpc/diagnostics', build_hz, warn=0.76, fail=0.5)]
    else:
        specs.append(spec('commander', '/NS_1/qddot_nom' if cbf else '/NS_1/qddot_safe', 100.0))
    if cbf:
        specs.append(spec('CBF filter', '/NS_1/qddot_safe', 300.0))
    specs.append(spec('torque command', '/NS_1/torque_cmd', 100.0))
    if human:
        fps = camera_fps if mode == 'real' else bag_fps
        if mode == 'real':
            specs += [spec('camera colour', '/camera/camera/color/camera_info', fps),
                      spec('camera depth', '/camera/camera/aligned_depth_to_color/camera_info', fps),
                      spec('depth distances', '/cbf/per_link_distances', fps)]
        specs += [spec('tracker', ('/human/left_arm_state', '/human/right_arm_state', '/human/arm_state'),
                       min(fps, 29.0), fail=0.55),
                  spec('person distances', '/human/per_link_distances', min(fps, 29.0), fail=0.55)]
    return specs


@dataclass
class RateResult:
    spec: RateSpec
    topic: Optional[str]         # the one measured (None: none of them exists)
    hz: float
    max_gap_s: float
    status: str

    def row(self) -> str:
        if self.topic is None:
            return f'  [{self.status:^4}] {self.spec.name:<17} not published ({", ".join(self.spec.topics)})'
        gap = f', longest gap {self.max_gap_s * 1e3:.0f} ms' if self.max_gap_s > 0 else ''
        return (f'  [{self.status:^4}] {self.spec.name:<17} {self.hz:6.1f} Hz (nominal {self.spec.nominal:g}'
                f'{gap})  {self.topic}')


class RateWindow:
    """Arrival times per topic over the last `window` seconds (fed from the subscriptions)."""

    def __init__(self, window: float = 3.0):
        self.window = float(window)
        self.times: Dict[str, List[float]] = {}

    def add(self, topic: str, t: float) -> None:
        s = self.times.setdefault(topic, [])
        s.append(t)
        cut = t - self.window
        i = 0
        while i < len(s) and s[i] < cut:
            i += 1
        if i:
            del s[:i]

    def rate(self, topic: str, now: float) -> Tuple[float, float]:
        """(Hz over the window up to now, longest gap incl. the one to now); (0, inf) without messages."""
        s = [t for t in self.times.get(topic, []) if t >= now - self.window]
        if not s:
            return 0.0, float('inf')
        gaps = [b - a for a, b in zip(s, s[1:])] + [now - s[-1]]
        return len(s) / self.window, max(gaps)


def judge(spec: RateSpec, window: RateWindow, now: float, existing: Iterable[str]) -> RateResult:
    existing = set(existing)
    topic = next((t for t in spec.topics if t in existing), None)
    if topic is None:
        # not yet in the graph: maybe a subscription saw it anyway
        topic = next((t for t in spec.topics if window.times.get(t)), None)
    if topic is None:
        return RateResult(spec, None, 0.0, float('inf'), FAIL)
    hz, gap = window.rate(topic, now)
    status = OK if hz >= spec.warn else (WARN if hz >= spec.fail else FAIL)
    return RateResult(spec, topic, hz, gap if gap != float('inf') else 0.0, status)


def rates_report(results: Sequence[RateResult], title: str) -> str:
    lines = [title] + [r.row() for r in results]
    bad = [r.spec.name for r in results if r.status == FAIL]
    slow = [r.spec.name for r in results if r.status == WARN]
    lines.append('  -> ' + ('PROBLEMS: ' + ', '.join(bad) if bad else 'rates OK')
                 + (f' (slow: {", ".join(slow)})' if slow else ''))
    return '\n'.join(lines)


def spoken_problem(results: Sequence[RateResult]) -> str:
    """'' or one short sentence on the FAIL rows: 'Warning, camera colour and tracker too slow.'"""
    bad = [r.spec.name for r in results if r.status == FAIL]
    if not bad:
        return ''
    names = bad[0] if len(bad) == 1 else ', '.join(bad[:-1]) + ' and ' + bad[-1]
    return f'Warning, {names} too slow.'


# ── The PC ──────────────────────────────────────────────────────────────────────────────────────────────────────

@dataclass
class Load:
    cpu_total: float = float('nan')          # [%] all cores
    cpu_others: float = float('nan')         # [%] all cores, without the excluded processes (ours)
    cpu_busy_cores: int = 0                  # cores above 90 %
    cores: int = 0
    top: List[Tuple[str, float]] = field(default_factory=list)   # (process, % of one core)
    mem_used: float = float('nan')           # [%]
    gpu_util: float = float('nan')           # [%]
    gpu_mem_used: float = float('nan')       # [MiB]
    gpu_mem_total: float = float('nan')
    gpu_temp: float = float('nan')           # [°C]

    def line(self) -> str:
        parts = []
        if self.cpu_total == self.cpu_total:
            parts.append(f'CPU {self.cpu_total:.0f} % ({self.cpu_busy_cores}/{self.cores} cores > 90 %)')
        if self.mem_used == self.mem_used:
            parts.append(f'RAM {self.mem_used:.0f} %')
        if self.gpu_util == self.gpu_util:
            parts.append(f'GPU {self.gpu_util:.0f} %, {self.gpu_mem_used / 1024:.1f}/'
                         f'{self.gpu_mem_total / 1024:.1f} GB, {self.gpu_temp:.0f} C')
        if self.top:
            parts.append('top: ' + ', '.join(f'{n} {p:.0f}%' for n, p in self.top))
        return ' | '.join(parts) if parts else 'load not measured (no psutil, no nvidia-smi)'


def parse_nvidia_smi(text: str) -> Optional[Tuple[float, float, float, float]]:
    """'util, mem used, mem total, temp' (csv, noheader, nounits) of the first GPU."""
    for line in text.splitlines():
        parts = [p.strip() for p in line.split(',')]
        if len(parts) >= 4:
            try:
                return tuple(float(p) for p in parts[:4])  # type: ignore[return-value]
            except ValueError:
                continue
    return None


def own_tree(pid: Optional[int] = None) -> set:
    """pid (default this process) and all its descendants: excluded from the 'others' load."""
    try:
        import psutil
        p = psutil.Process(pid or os.getpid())
        return {p.pid} | {c.pid for c in p.children(recursive=True)}
    except Exception:  # noqa: BLE001
        return {pid or os.getpid()}


def measure_load(interval: float = 1.0, top_n: int = 3, exclude: Iterable[int] = ()) -> Load:
    """CPU over `interval` (all processes; the busiest named, not counting `exclude`), RAM, GPU (nvidia-smi)."""
    exclude = set(exclude)
    load = Load()
    try:
        import psutil
        procs = list(psutil.process_iter(['name', 'cmdline']))
        for p in procs:
            try:
                p.cpu_percent(None)
            except Exception:  # noqa: BLE001
                pass
        per_core = psutil.cpu_percent(interval=interval, percpu=True)
        load.cores = len(per_core)
        load.cpu_total = sum(per_core) / max(len(per_core), 1)
        load.cpu_busy_cores = sum(1 for c in per_core if c > 90.0)
        load.mem_used = psutil.virtual_memory().percent
        usage = []
        for p in procs:
            if p.pid in exclude:
                continue
            try:
                cmd = p.info.get('cmdline') or []
                label = _process_label(p.info.get('name') or '', cmd)
                if '-c' in cmd[1:2] or label.startswith('from multiprocessing'):
                    parent = p.parent()   # a multiprocessing worker: named after who spawned it
                    label = (_process_label(parent.name(), parent.cmdline()) if parent else 'python') + ' worker'
                usage.append((label, p.cpu_percent(None)))
            except Exception:  # noqa: BLE001
                pass
        usage.sort(key=lambda x: -x[1])
        load.cpu_others = sum(u for _, u in usage) / max(load.cores, 1)
        load.top = [u for u in usage[:top_n] if u[1] >= 5.0]
    except ImportError:
        pass
    if shutil.which('nvidia-smi'):
        try:
            out = subprocess.run(['nvidia-smi', '--query-gpu=utilization.gpu,memory.used,memory.total,temperature.gpu',
                                  '--format=csv,noheader,nounits'], capture_output=True, text=True, timeout=3.0)
            gpu = parse_nvidia_smi(out.stdout)
            if gpu:
                load.gpu_util, load.gpu_mem_used, load.gpu_mem_total, load.gpu_temp = gpu
        except (OSError, subprocess.TimeoutExpired):
            pass
    return load


def _process_label(name: str, cmdline: Sequence[str]) -> str:
    """python3 -> the script or ROS executable it runs (mpc_commander, human_tracker...)."""
    if name.startswith('python') and cmdline:
        if len(cmdline) > 1 and cmdline[1] == '-c':
            return 'python -c'
        for arg in cmdline[1:]:
            if not arg.startswith('-'):
                base = os.path.basename(arg)
                return base[:-3] if base.endswith('.py') else base
    return name


def load_checks(load: Load) -> List[Tuple[str, str, str]]:
    """(name, status, detail) rows of the startup table, BEFORE anything of ours runs: what else loads the PC."""
    rows = []
    if load.cpu_total == load.cpu_total:
        others = load.cpu_others if load.cpu_others == load.cpu_others else load.cpu_total
        status = OK if others < 20.0 else (WARN if others < 50.0 else FAIL)
        top = ', '.join(f'{n} {p:.0f}%' for n, p in load.top) or 'nothing else busy'
        rows.append(('CPU load', status, f'others {others:.0f} % of {load.cores} cores (all {load.cpu_total:.0f} %, '
                                         f'{load.cpu_busy_cores} cores saturated); {top}'))
    else:
        rows.append(('CPU load', WARN, 'psutil missing: not measured'))
    if load.gpu_util == load.gpu_util:
        mem = load.gpu_mem_used / max(load.gpu_mem_total, 1.0)
        status = OK if load.gpu_util < 30.0 and mem < 0.7 else (WARN if load.gpu_util < 80.0 and mem < 0.9 else FAIL)
        rows.append(('GPU', status, f'{load.gpu_util:.0f} % busy, {load.gpu_mem_used / 1024:.1f}/'
                                    f'{load.gpu_mem_total / 1024:.1f} GB, {load.gpu_temp:.0f} C'))
    else:
        rows.append(('GPU', WARN, 'nvidia-smi missing: not measured (Whisper on the CPU?)'))
    return rows


def check_power(root: str = '/sys/class/power_supply') -> Tuple[str, str, str]:
    """A laptop on battery slows the CPU / GPU (Federico's 12/11 demo: tracker 21 Hz instead of 30)."""
    try:
        adapters = [d for d in os.listdir(root) if os.path.isfile(os.path.join(root, d, 'online'))
                    and open(os.path.join(root, d, 'type')).read().strip() == 'Mains']
    except OSError:
        return ('power', OK, 'no power supply info (desktop?)')
    if not adapters:
        return ('power', OK, 'no AC adapter (desktop)')
    online = any(open(os.path.join(root, d, 'online')).read().strip() == '1' for d in adapters)
    return ('power', OK, 'AC') if online else ('power', FAIL, 'ON BATTERY: plug the charger in (slower CPU / GPU)')


def check_disk(path: str, min_gb: float = 5.0) -> Tuple[str, str, str]:
    try:
        free = shutil.disk_usage(path).free / 1e9
    except OSError as exc:
        return ('disk', WARN, f'{path}: {exc}')
    status = OK if free >= 2 * min_gb else (WARN if free >= min_gb else FAIL)
    return ('disk', status, f'{free:.0f} GB free on {path}')

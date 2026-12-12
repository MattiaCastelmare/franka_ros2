"""Startup checks of voice_commander: is everything the run needs there? OK / WARN / FAIL table.

Real robot (FR3): this PC on the robot's subnet, the robot (FCI) answering, the RealSense on USB.
Simulation (the FR3 twin): the bag of the recorded person. Always: the launch files and the
named poses (the node adds the models, the microphone, the speakers and the room noise).

Each check is a plain function returning a Check, so they run in threads next to the room noise
measurement and are tested without ROS.
"""

from __future__ import annotations

import os
import re
import subprocess
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional

OK, WARN, FAIL = 'OK', 'WARN', 'FAIL'


@dataclass
class Check:
    name: str
    status: str          # OK | WARN | FAIL
    detail: str = ''


def _run(cmd: List[str], timeout: float) -> Optional[subprocess.CompletedProcess]:
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired):
        return None


def check_network(robot_ip: str) -> Check:
    """This PC has an address in the FR3's /24 on one of its interfaces (the FCI link)."""
    out = _run(['ip', '-4', '-o', 'addr'], 3.0)
    if out is None:
        return Check('network', WARN, "'ip' not available: not checked")
    prefix = '.'.join(robot_ip.split('.')[:3]) + '.'
    for line in out.stdout.splitlines():
        m = re.search(r'\binet (\d+\.\d+\.\d+\.\d+)/', line)
        if m and m.group(1).startswith(prefix):
            return Check('network', OK, f'{m.group(1)} on {line.split()[1]}')
    return Check('network', FAIL, f'no address in {prefix}0/24 (the robot at {robot_ip}): cable in? network set?')


def check_controller(controller_ip: str) -> Check:
    """The FR3's controller answers a ping (a missing reply is a warning: ICMP may be filtered). FCI must also
    be activated in Desk (brakes open): not checkable from here."""
    out = _run(['ping', '-c', '1', '-W', '1', controller_ip], 3.0)
    if out is None:
        return Check('controller', WARN, "'ping' not available: not checked")
    if out.returncode == 0:
        ms = re.search(r'time=([\d.]+) ms', out.stdout)
        return Check('controller', OK, f'{controller_ip} answers'
                     + (f' ({float(ms.group(1)):.1f} ms)' if ms else ''))
    return Check('controller', WARN, f'{controller_ip} does not answer ping: robot on? FCI active in Desk?')


def parse_realsense(text: str) -> List[str]:
    """'D455 #123456' for every camera in `rs-enumerate-devices -s` output."""
    found = []
    for line in text.splitlines():
        # "Intel RealSense D455  <serial>" (older librealsense) or "RealSense D455  <serial>"
        m = re.match(r'\s*(?:Intel\s+)?RealSense\s+(\S+)\s+(\d{6,})', line)
        if m:
            found.append(f'{m.group(1)} #{m.group(2)}')
    return found


def check_camera() -> Check:
    out = _run(['rs-enumerate-devices', '-s'], 10.0)
    if out is None:
        return Check('camera', WARN, "'rs-enumerate-devices' not available: not checked")
    cameras = parse_realsense(out.stdout)
    if cameras:
        return Check('camera', OK, ', '.join(cameras))
    return Check('camera', FAIL, 'no RealSense found: USB cable? (another process using it?)')


def check_bag(name: str) -> Check:
    """The bag of the recorded person (human_bag: a path, or a name under /bags)."""
    path = os.path.expanduser(name if os.path.isabs(name) else os.path.join('/bags', name))
    if not os.path.isfile(os.path.join(path, 'metadata.yaml')):
        return Check('bag', FAIL, f'{path}: no metadata.yaml')
    calib = os.path.isfile(os.path.join(path, 'camera_extrinsics.yaml'))
    note = ', own calibration' if calib else " (today's camera calibration)"
    return Check('bag', OK, f'{path}{note}')


def check_launch_files(package: str, files: Iterable[str]) -> Check:
    from ament_index_python.packages import get_package_share_directory
    try:
        share = get_package_share_directory(package)
    except Exception as exc:  # noqa: BLE001
        return Check('launch files', FAIL, str(exc))
    missing = [f for f in files if not os.path.isfile(os.path.join(share, 'launch', f))]
    if missing:
        return Check('launch files', FAIL, 'missing: ' + ', '.join(missing))
    return Check('launch files', OK, ', '.join(files))


def check_poses(poses: Dict[str, list], needed: Iterable[str]) -> Check:
    missing = [p for p in needed if p not in poses]
    if missing:
        return Check('poses', FAIL, 'missing in poses.yaml: ' + ', '.join(missing))
    return Check('poses', OK, ', '.join(needed))


def report(checks: List[Check], mode: str) -> str:
    """The terminal table."""
    width = max(len(c.name) for c in checks)
    lines = [f'voice_commander: startup checks (mode {mode})']
    for c in checks:
        lines.append(f'  [{c.status:^4}] {c.name:<{width}}  {c.detail}')
    failed = [c.name for c in checks if c.status == FAIL]
    warned = [c.name for c in checks if c.status == WARN]
    if failed:
        lines.append(f'  -> NOT READY: {", ".join(failed)}')
    else:
        lines.append('  -> all OK' + (f' (warnings: {", ".join(warned)})' if warned else ''))
    return '\n'.join(lines)


# ── the voice commander's own checks ────────────────────────────────────────────────────────────────────

def check_pc() -> List[Check]:
    """What else loads the PC before the run (our own processes not counted), power, disk
    (27/11/2026, voice/health.py)."""
    from franka_experiments.voice import health
    load = health.measure_load(1.0, exclude=health.own_tree())
    rows = health.load_checks(load) + [health.check_power(),
                                       health.check_disk(os.environ.get('HOME', '/'))]
    return [Check(*r) for r in rows]


def check_jobs(launch_args: Dict[str, str], poses, p) -> list:
    """The checks that need no model (callables): run in threads during the model loading."""
    from franka_experiments.voice.vocabulary import VOCAB
    jobs = [lambda: check_launch_files(p['launch_package'], [p['launch_file']]),
            lambda: check_poses(poses, [k for k, v in VOCAB.keywords.items() if v[0] == 'goto']),
            check_pc]
    if launch_args['mode'] == 'real':
        try:
            from franka_experiments.utils.config import load_launch_defaults
            defaults = load_launch_defaults()[0]
        except Exception:  # noqa: BLE001
            defaults = {}
        robot = launch_args.get('robot_ip', defaults.get('robot_ip', '192.168.1.10'))
        jobs += [lambda: check_network(robot), lambda: check_controller(robot), check_camera]
    elif launch_args.get('human_bag'):
        jobs.append(lambda: check_bag(launch_args['human_bag']))
    return jobs


def check_speakers(p) -> Check:
    if not p['speak']:
        return Check('speakers', WARN, 'not used (speak:=false)')
    try:
        import sounddevice as sd
        from franka_experiments.voice.audio import TTS_RATE, _device, _stream_settings
        rate, channels, name = _stream_settings(sd, _device(p['output_device']), 'output', TTS_RATE)
        return Check('speakers', OK, f'{name}, {rate} Hz, {channels} ch')
    except Exception as exc:  # noqa: BLE001
        return Check('speakers', FAIL, str(exc))

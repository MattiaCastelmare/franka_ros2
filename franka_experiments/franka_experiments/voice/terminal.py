"""voice_commander's terminal: one readable line per event, the details stay in the ROS log file.

    voice_commander: loading the voice models...          info()     progress, startup
    ROBOT:   Simulation, all checks passed. Ready.          robot()    what the node says
    YOU:     franka mpc filter                                you()      what it heard
    COMMAND: commander = mpc                                command()  what it does
    RUN:       42 s | cycle 3 MOVE_TO_PICK | clock 1.00     run()      the running task, periodic
    ERROR:   speakers: ...                                  error()    what failed

Thread-safe (the speakers, the microphone and the node's timers print from different threads).
"""

from __future__ import annotations

import math
import sys
import threading
import time
from typing import Dict, Optional, TextIO, Tuple


def run_line(elapsed: float, topics: Dict[str, Tuple[float, object]], paused: bool,
             stale_s: float = 1.0, now: Optional[float] = None) -> str:
    """The RUN line, the same with the nominal commander and the MPC, with or without the filter:
    time | cycle and phase | task clock rate | tracking error | human distance | CBF d_min | MPC
    solve | HELD. topics: name → (receipt monotonic time, value) for
      'phase', 'cycle'  /task/phase, /task/cycle (latched: never stale)
      'clock'           /task/clock [s, s_dot, ee_err]
      'human'           /human/robot_distance [m] (tracking on and the person seen)
      'cbf'             /cbf_status [n_rows, slack, fault, n_violated, d_min, ...]
      'mpc'             /mpc/diagnostics as (solved, fallback, solve_time_ms)
    A topic older than stale_s (or never received) is left out."""
    now = time.monotonic() if now is None else now

    def fresh(key):
        return key in topics and (key in ('phase', 'cycle') or now - topics[key][0] <= stale_s)

    parts = [f'{elapsed:4.0f} s']
    if fresh('cycle') or fresh('phase'):
        cycle = f"cycle {int(topics['cycle'][1]) + 1} " if fresh('cycle') else ''
        parts.append(f"{cycle}{topics['phase'][1] if fresh('phase') else ''}".strip())
    if fresh('clock') and len(topics['clock'][1]) >= 3:
        clock = topics['clock'][1]
        parts.append(f'clock {clock[1]:.2f}')
        parts.append(f'err {clock[2] * 1e3:.0f} mm')
    if fresh('human') and math.isfinite(topics['human'][1]):
        parts.append(f"human {topics['human'][1]:.2f} m")
    if fresh('cbf') and len(topics['cbf'][1]) >= 5:
        cbf = topics['cbf'][1]
        if math.isfinite(cbf[4]):
            parts.append(f'cbf d_min {cbf[4]:.2f} m')
        if cbf[2] > 0.0:
            parts.append('CBF FAULT')
    if fresh('mpc'):
        solved, fallback, solve_ms = topics['mpc'][1][:3]
        parts.append('mpc FALLBACK' if fallback else
                     f'mpc {solve_ms:.1f} ms' if solved else 'mpc NOT SOLVED')
    if paused:
        parts.append('HELD')
    return ' | '.join(parts)


class VoiceTerminal:
    """The tagged lines of voice_commander on one stream (stdout)."""

    TAG_WIDTH = 9          # "COMMAND: " and the text aligned after every tag

    def __init__(self, stream: Optional[TextIO] = None, name: str = 'voice_commander'):
        self._stream = stream
        self._name = name
        self._lock = threading.Lock()

    def _print(self, text: str):
        with self._lock:
            print(text, file=self._stream or sys.stdout, flush=True)

    def _tagged(self, tag: str, text: str):
        self._print(f'{tag + ":":<{self.TAG_WIDTH}}{text}')

    def robot(self, text: str):
        """What the node says (printed when it is played)."""
        self._tagged('ROBOT', text)

    def you(self, text: str, note: str = ''):
        """What the microphone heard from the operator; note: why it was ignored."""
        self._tagged('YOU', f'{text}   ({note})' if note else text)

    def command(self, text: str):
        """What the node does: settings, launches, pauses, poses."""
        self._tagged('COMMAND', text)

    def error(self, text: str):
        self._tagged('ERROR', text)

    def run(self, elapsed: float, topics: Dict[str, Tuple[float, object]], paused: bool):
        """The periodic one-line state of the running task."""
        self._tagged('RUN', run_line(elapsed, topics, paused))

    def info(self, text: str):
        """Startup and progress lines, prefixed with the node's name."""
        self._print(f'{self._name}: {text}')

    def block(self, text: str):
        """A multi-line block as is (the startup checks table)."""
        self._print(text)


#: The one terminal of the voice_commander process
TERM = VoiceTerminal()

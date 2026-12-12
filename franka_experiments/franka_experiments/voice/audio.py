"""Audio helpers of the voice commander: devices, resampling, levels, the noise gate, the utterance segmenter."""

from __future__ import annotations

import collections
import os
import threading
from typing import List, Optional, Tuple

import numpy as np


SAMPLE_RATE = 16_000
FRAME = 512                       # Silero VAD frame at 16 kHz: 32 ms
TTS_RATE = 24_000                 # Kokoro output


def _lower_thread_priority(nice: int):
    """Niceness of the calling thread only (Linux: per thread). The control nodes keep the CPU,
    and the launch, spawned from the node's thread, keeps niceness 0."""
    if nice > 0:
        try:
            os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), nice)
        except OSError:
            pass


def _device(value):
    """sounddevice device from a parameter: '' = default, '6' = index 6, else a name."""
    value = str(value).strip()
    return None if not value else int(value) if value.isdigit() else value


def _stream_settings(sd, device, kind: str, rate: int):
    """(sample rate, channels, name) the device opens with: `rate` mono if it can, else its own
    rate (and/or all its channels). Through PulseAudio any rate works; a raw ALSA card (container
    without the Pulse socket) often takes only 48 kHz: the audio is then resampled here."""
    info = sd.query_devices(device, kind)
    check = sd.check_input_settings if kind == 'input' else sd.check_output_settings
    native = int(info['default_samplerate'])
    most = max(1, int(info[f'max_{kind}_channels']))
    for r, ch in ((rate, 1), (native, 1), (rate, most), (native, most)):
        try:
            check(device=device, samplerate=r, channels=ch, dtype='float32')
            return r, ch, info['name']
        except Exception:  # noqa: BLE001 - try the next combination
            continue
    raise RuntimeError(f"{kind} device '{info['name']}': neither {rate} Hz nor {native} Hz "
                       f'opens (channels 1 or {most})')


class Resampler:
    """Streaming polyphase resampler: blocks in, blocks out, as if the whole stream had been
    resampled at once (left context kept, `pad` samples of look-ahead held back)."""

    def __init__(self, rate_in: int, rate_out: int):
        from math import gcd
        g = gcd(int(rate_in), int(rate_out))
        self.up, self.down = int(rate_out) // g, int(rate_in) // g
        # filter half-length of resample_poly is ~10 input samples per side for up < down
        self.pad = self.down * -(-64 // self.down)
        self.buf = np.zeros(self.pad, dtype=np.float32)

    def __call__(self, x: np.ndarray) -> np.ndarray:
        if self.up == self.down:
            return x
        from scipy.signal import resample_poly
        self.buf = np.concatenate([self.buf, x.astype(np.float32)])
        n = (len(self.buf) - 2 * self.pad) // self.down * self.down
        if n <= 0:
            return np.zeros(0, dtype=np.float32)
        y = resample_poly(self.buf[:n + 2 * self.pad], self.up, self.down)
        a = self.pad * self.up // self.down
        out = y[a:a + n * self.up // self.down].astype(np.float32)
        self.buf = self.buf[n:]
        return out


def frame_db(frame: np.ndarray) -> float:
    """RMS level of an audio frame [dBFS]."""
    return float(20.0 * np.log10(np.sqrt(np.mean(np.square(frame))) + 1e-9))


class NoiseFloor:
    """The room's background level [dBFS]: the median of the first `calibration_frames` frames, then
    an exponential average (time constant `tau_frames`) over the frames with no speech in them
    (not voiced, and not while the node speaks). An utterance passes the gate only `min_snr_db`
    above it: a voice from across the room, or a person speaking to someone else, arrives weaker
    than the operator speaking to the robot."""

    def __init__(self, calibration_frames: int, tau_frames: float, min_snr_db: float):
        self.calibration_frames = max(1, int(calibration_frames))
        self.alpha = 1.0 / max(1.0, float(tau_frames))
        self.min_snr_db = float(min_snr_db)
        self._calibration: List[float] = []
        self.floor: Optional[float] = None

    @property
    def calibrated(self) -> bool:
        return self.floor is not None

    def update(self, db: float):
        """One frame with no speech in it."""
        if self.floor is None:
            self._calibration.append(db)
            if len(self._calibration) >= self.calibration_frames:
                self.floor = float(np.median(self._calibration))
        else:
            self.floor += self.alpha * (db - self.floor)

    @staticmethod
    def level(audio: np.ndarray) -> float:
        """Speech level of an utterance: the 90th percentile of its frame levels (the loud part of
        the words, not the pauses and the pre-roll)."""
        n = len(audio) // FRAME * FRAME
        frames = audio[:n].reshape(-1, FRAME) if n else audio[None, :]
        return float(np.percentile([frame_db(f) for f in frames], 90))

    def passes(self, audio: np.ndarray) -> Tuple[bool, float, float]:
        """(goes to the ASR, level, SNR). Before the calibration, and with min_snr_db <= 0, all do:
        the gate never makes the node deaf (a stop must get through)."""
        level = self.level(audio)
        if self.floor is None:
            return True, level, float('nan')
        snr = level - self.floor
        return self.min_snr_db <= 0.0 or snr >= self.min_snr_db, level, snr


class Segmenter:
    """Frames → utterances, as HRAI's microphone node: speech starts on the first voiced frame,
    ends after `silence_frames` unvoiced ones. Adds a pre-roll (the first consonant comes before
    the VAD fires: the 's' of 'stop') and drops blips shorter than `min_speech_frames`."""

    def __init__(self, silence_frames=16, min_speech_frames=4, max_frames=190, preroll_frames=10):
        self.silence_frames = silence_frames
        self.min_speech_frames = min_speech_frames
        self.max_frames = max_frames
        self.preroll = collections.deque(maxlen=preroll_frames)
        self.frames: List[np.ndarray] = []
        self.active = False
        self.silence = self.voiced = 0
        self.overlap = False

    def push(self, frame: np.ndarray, voiced: bool, overlap: bool):
        """Feed one frame; returns (audio float32, overlapped node's speech) at the end."""
        if not self.active:
            if not voiced:
                self.preroll.append(frame)
                return None
            self.active, self.frames = True, list(self.preroll)
            self.preroll.clear()
            self.silence = self.voiced = 0
            self.overlap = False
        self.frames.append(frame)
        self.overlap |= overlap
        if voiced:
            self.voiced += 1
            self.silence = 0
        else:
            self.silence += 1
        if self.silence < self.silence_frames and len(self.frames) < self.max_frames:
            return None
        self.active = False
        frames, self.frames = self.frames, []
        if self.voiced < self.min_speech_frames:
            return None
        return np.concatenate(frames), self.overlap


def louder(audio: np.ndarray, gain_db: float) -> np.ndarray:
    """Kokoro speaks at ~-26 dBFS rms (peaks -7): gain_db more, through a soft limiter (tanh:
    linear for quiet samples, never above full scale), so a loud setting never clips harshly."""
    if gain_db <= 0.0:
        return audio
    return np.tanh(audio * 10.0 ** (gain_db / 20.0)).astype(np.float32)


def trim_silence(audio: np.ndarray, rate: int, floor_db: float = 40.0, lead_s: float = 0.03,
                 tail_s: float = 0.08) -> np.ndarray:
    """The phrase without Kokoro's silence around it (~0.36 s before, ~0.45 s after, 25/11/2026):
    the voice starts a third of a second sooner. Kept: lead_s / tail_s around the 10 ms frames
    within floor_db of the loudest one."""
    n = max(1, rate // 100)
    if len(audio) < 2 * n:
        return audio
    frames = audio[:len(audio) // n * n].reshape(-1, n)
    db = 10.0 * np.log10((frames.astype(np.float64) ** 2).mean(axis=1) + 1e-12)
    loud = np.flatnonzero(db > db.max() - floor_db)
    start = max(0, loud[0] * n - int(lead_s * rate))
    end = min(len(audio), (loud[-1] + 1) * n + int(tail_s * rate))
    return audio[start:end]

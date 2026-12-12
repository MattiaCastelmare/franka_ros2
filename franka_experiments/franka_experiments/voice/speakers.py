"""The voice commander's speakers: Kokoro TTS played with sounddevice, one phrase at a time in its thread."""

from __future__ import annotations

import collections
import queue
import threading
import time
from typing import Optional

import numpy as np

from franka_experiments.voice.terminal import TERM
from franka_experiments.voice.audio import TTS_RATE, _device, _lower_thread_priority, _stream_settings, louder, trim_silence


class Speakers:
    """Kokoro TTS → sounddevice, one phrase at a time in its own thread (HRAI speakers node)."""

    def __init__(self, logger, enabled, voice, lang, speed, device, nice, gain_db=0.0,
                 echo_tail_s=1.2):
        self.logger = logger
        self.echo_tail_s = float(echo_tail_s)
        self.enabled = enabled
        self.gain_db = float(gain_db)
        self.voice, self.speed, self.device, self.nice = voice, speed, device, nice
        self.pipeline = None
        if enabled:
            from kokoro import KPipeline
            self.pipeline = KPipeline(lang_code=lang, repo_id='hexgrad/Kokoro-82M')
        self.queue: 'queue.Queue' = queue.Queue()
        # Phrases synthesised ahead (prepare) or already said: text → audio chunks. The start
        # announcement is prepared as soon as the settings change, so "franka start" speaks at once
        self._cache: 'collections.OrderedDict' = collections.OrderedDict()
        self._prepare: 'queue.Queue' = queue.Queue()
        self.speaking_until = 0.0     # monotonic time the speakers are (and echo) busy until
        self.recent: 'collections.deque' = collections.deque(maxlen=3)   # phrases just said
        self._busy = False
        self._interrupted = False
        self._stop = False
        self._out = None              # (rate, channels) of the output device, on first use
        # One synthesis at a time (Kokoro's pipeline), the phrases ahead in their own thread (9/12/2026): in the
        # speakers' thread a phrase said meanwhile waited for the one in synthesis, a cached "Starting." too
        # (the start announced 2-4.7 s after "franka start" on the robot)
        self._synth_lock = threading.Lock()
        self.thread = threading.Thread(target=self._run, name='voice_speakers', daemon=True)
        self.thread.start()
        self._prepare_thread = threading.Thread(target=self._run_prepare, name='voice_tts_ahead', daemon=True)
        self._prepare_thread.start()

    def speaking(self) -> bool:
        """The node's voice may be in the microphone: while playing, and echo_tail_s after (the
        sound leaves PipeWire's buffers well after sd.wait() returns: 0.6 s let "Holding" back in)."""
        return self._busy or time.monotonic() < self.speaking_until + self.echo_tail_s

    def say(self, text, then=None, interrupt=False, started=None):
        """Queue text; started() when its sound begins (after the synthesis), then() once played."""
        if interrupt:
            self._flush()
        self.queue.put((text, then, started))

    def prepare(self, text):
        """Synthesise text in the idle time, for a say() that may follow (the start announcement)."""
        if self.enabled and text not in self._cache:
            self._prepare.put(text)

    def _flush(self):
        try:
            while True:
                self.queue.get_nowait()
        except queue.Empty:
            pass
        # Only a flag: the speakers' thread stops its own stream within a block. sd.stop() from
        # this thread deadlocked against the playing one (PulseAudio, 25/11/2026: "franka home"
        # over "Halting" froze the whole node, shutdown included)
        self._interrupted = True

    def _kokoro(self, text):
        """Kokoro audio of the whole phrase in one piece (split only at newlines). Split at each
        sentence, every '.' cost a gap as long as the next sentence's synthesis: the phrases are
        short, one synthesis is quicker than the gaps."""
        for result in self.pipeline(text, voice=self.voice, speed=self.speed,
                                    split_pattern=r'\n+'):
            audio = getattr(result, 'audio', None)
            if audio is None and len(result) >= 3:
                audio = result[2]
            if audio is not None:
                audio = audio.cpu().numpy() if hasattr(audio, 'cpu') else np.asarray(audio)
                yield louder(np.clip(audio.astype(np.float32), -1.0, 1.0), self.gain_db)

    def _chunks(self, text):
        for audio in self._kokoro(text):
            yield trim_silence(audio, TTS_RATE)

    def _synth(self, text) -> Optional[np.ndarray]:
        chunks = list(self._chunks(text))
        return np.concatenate(chunks) if chunks else None

    def _cached(self, text, cache_max=128):
        """The phrase's audio chunks, synthesised once (one synthesis at a time: _synth_lock)."""
        chunks = self._cache.get(text)
        if chunks is not None:
            return chunks
        with self._synth_lock:
            if text in self._cache:           # synthesised ahead while this one waited
                return self._cache[text]
            chunks = list(self._chunks(text))
            self._cache[text] = chunks
            while len(self._cache) > cache_max:
                self._cache.popitem(last=False)
        return chunks

    def _run(self):
        _lower_thread_priority(self.nice)
        while not self._stop:
            try:
                text, then, started = self.queue.get(timeout=0.2)
            except queue.Empty:
                continue
            self.logger.info(f'[speakers] "{text}"')
            self.recent.append(text)
            TERM.robot(text)
            if self.enabled:
                self._busy = True
                try:
                    import sounddevice as sd
                    self._interrupted = False
                    for k, audio in enumerate(self._cached(text)):
                        if self._interrupted:
                            break
                        if k == 0 and started is not None:
                            started()
                        self.speaking_until = time.monotonic() + len(audio) / TTS_RATE
                        rate, channels = self._output(sd)
                        self._play(sd, self._adapt(audio, rate, channels), rate, channels)
                except Exception as exc:  # noqa: BLE001 - no speakers must not stop the node
                    self.logger.error(f'[speakers] TTS/playback failed: {exc}')
                    TERM.error(f'speakers: {exc}')
                    if started is not None:
                        started()             # no voice must not hold the launch back
                finally:
                    self.speaking_until = time.monotonic()
                    self._busy = False
            elif started is not None:
                started()
            if then is not None:
                then()

    def _run_prepare(self):
        """The phrases ahead (prepare), one at a time, never while a phrase waits to be said: that one takes the
        synthesis first."""
        _lower_thread_priority(self.nice)
        prepared, t_prepare = 0, None
        while not self._stop:
            try:
                text = self._prepare.get(timeout=0.2)
            except queue.Empty:
                continue
            while not self._stop and (not self.queue.empty() or self._busy):
                time.sleep(0.05)
            if not self.enabled or text in self._cache:
                continue
            try:
                t_prepare = t_prepare or time.monotonic()
                self._cached(text)
                prepared += 1
                if self._prepare.empty():
                    self.logger.info(f'[speakers] {prepared} phrases synthesised ahead '
                                     f'in {time.monotonic() - t_prepare:.1f} s')
                    prepared, t_prepare = 0, None
            except Exception as exc:  # noqa: BLE001
                self.logger.warning(f'[speakers] prepare failed: {exc}')

    def _play(self, sd, data, rate, channels, block_s=0.05):
        """Blocking writes of block_s, all in this thread: an interruption (another phrase with
        interrupt=True) stops the sound within a block, and nothing touches PortAudio from outside."""
        block = max(1, int(rate * block_s))
        data = np.ascontiguousarray(data.reshape(len(data), channels) if data.ndim == 1
                                    else data, dtype=np.float32)
        with sd.OutputStream(samplerate=rate, channels=channels, dtype='float32',
                             device=_device(self.device)) as stream:
            for i in range(0, len(data), block):
                if self._interrupted or self._stop:
                    stream.abort()            # drop what is queued: the new phrase goes now
                    return
                stream.write(data[i:i + block])

    def _output(self, sd):
        if self._out is None:
            rate, channels, name = _stream_settings(sd, _device(self.device), 'output', TTS_RATE)
            self._out = (rate, channels)
            self.logger.info(f'[speakers] playing on {name} at {rate} Hz, {channels} ch'
                             + (f' (resampled from {TTS_RATE})' if rate != TTS_RATE else ''))
        return self._out

    @staticmethod
    def _adapt(audio, rate, channels):
        if rate != TTS_RATE:
            from math import gcd
            from scipy.signal import resample_poly
            g = gcd(rate, TTS_RATE)
            audio = resample_poly(audio, rate // g, TTS_RATE // g).astype(np.float32)
        return np.repeat(audio[:, None], channels, axis=1) if channels > 1 else audio

    def close(self):
        self._stop = True

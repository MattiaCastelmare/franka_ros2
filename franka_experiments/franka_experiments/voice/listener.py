"""The voice commander's ears: microphone (PortAudio) → Silero VAD → noise gate → ASR (Whisper or Moonshine)."""

from __future__ import annotations

import os
import queue
import threading
import time

import numpy as np

from franka_experiments.voice.audio import (
    FRAME, SAMPLE_RATE, NoiseFloor, Resampler, Segmenter, frame_db, _device, _lower_thread_priority, _stream_settings)
from franka_experiments.voice.terminal import TERM
from franka_experiments.voice.vocabulary import VOCAB, asr_sure


def asr_hotwords() -> str:
    """The words Whisper is nudged towards: the wake word and every keyword of the yaml."""
    wake = list(VOCAB.wake_words[:1])        # the wake word itself, not the ASR's misspellings
    return ' '.join(wake + sorted(VOCAB.keywords))


class Transcriber:
    """Utterance (16 kHz float32) → text, with one of two backends:

      whisper    faster-whisper (CTranslate2), Whisper large-v3-turbo on the GPU, the keywords as
                 hotwords: 32/38 commands on the 25/11/2026 asr_bench clips, 0.2 s per utterance
      moonshine  transformers pipeline on the CPU: the light fallback (~1/40 on the same clips:
                 it never got "kuka")

    whisper that fails to load (no GPU, no weights) falls back to moonshine: the node still hears
    stop, worse. `name` says which one runs (the startup checks print it).

    prompt (whisper): text Whisper takes as said just before, so it spells "Kuka" (asr_bench s2
    25/11/2026: 41/41 commands with it, 38/41 with the hotwords alone). On a sound that is not
    speech Whisper may repeat it ("Kuka, pause."): the prompt holds only harmless commands.
    last_logprob: Whisper's mean token log-probability of the last call (0 = sure, moonshine 0).
    """

    def __init__(self, backend, model, device, compute_type, fallback_model, logger, prompt=''):
        self.backend = backend
        self.prompt = prompt or None
        self.last_logprob = 0.0
        if backend == 'whisper':
            try:
                self._load_whisper(model, device or 'cuda', compute_type)
                return
            except Exception as exc:  # noqa: BLE001 - keep a voice: fall back to moonshine
                logger.error(f'[asr] whisper {model} on {device or "cuda"}: {exc}')
                TERM.error(f'speech recognition: Whisper not available ({exc}); '
                           f'using {fallback_model}')
                self.backend, model, device = 'moonshine', fallback_model, ''
        self._load_moonshine(model, device)

    def _load_whisper(self, model, device, compute_type):
        from faster_whisper import WhisperModel
        self.model = WhisperModel(model, device=device, compute_type=compute_type)
        self.hotwords = asr_hotwords()
        self.name = f'Whisper {os.path.basename(str(model).rstrip("/"))} on {device} ({compute_type})'
        self(np.zeros(SAMPLE_RATE // 2, dtype=np.float32))      # warm-up: the first call is slow

    def _load_moonshine(self, model, device):
        import torch
        from transformers import pipeline
        device = device or ('cuda' if torch.cuda.is_available() else 'cpu')
        self.pipe = pipeline('automatic-speech-recognition', model=model, device=device)
        self.name = f'{model} on {device}'

    def __call__(self, audio: np.ndarray) -> str:
        if self.backend == 'whisper':
            segments, _ = self.model.transcribe(
                audio, language='en', beam_size=1, vad_filter=False, without_timestamps=True,
                condition_on_previous_text=False, hotwords=self.hotwords,
                initial_prompt=self.prompt)
            segments = list(segments)
            self.last_logprob = min((seg.avg_logprob for seg in segments), default=0.0)
            return ' '.join(seg.text.strip() for seg in segments).strip()
        seconds = len(audio) / SAMPLE_RATE
        return self.pipe({'raw': audio, 'sampling_rate': SAMPLE_RATE},
                         generate_kwargs={'max_new_tokens': int(8 * seconds) + 4}
                         ).get('text', '').strip()


class Listener:
    """Microphone (PortAudio) → Silero VAD → noise gate → ASR (Transcriber) → on_text(text, overlapped)."""

    def __init__(self, logger, on_text, on_active, speaking, *, device, vad_threshold,
                 silence_ms, min_speech_ms, max_utterance_s, asr_model, asr_device, nice,
                 noise_calibration_s=3.0, noise_tau_s=10.0, min_snr_db=0.0, asr_backend='moonshine',
                 asr_compute_type='float16', asr_fallback_model='UsefulSensors/moonshine-base',
                 asr_prompt='', asr_min_logprob=-1e9, asr_min_logprob_short=-1e9):
        import torch
        from silero_vad import load_silero_vad

        self.logger, self.on_text, self.on_active, self.speaking = (
            logger, on_text, on_active, speaking)
        self.torch = torch
        self.nice = nice
        self.device = device
        self.threshold = vad_threshold
        frame_ms = 1000.0 * FRAME / SAMPLE_RATE
        self.segmenter = Segmenter(
            silence_frames=max(1, round(silence_ms / frame_ms)),
            min_speech_frames=max(1, round(min_speech_ms / frame_ms)),
            max_frames=max(1, round(1000.0 * max_utterance_s / frame_ms)))
        self.noise = NoiseFloor(calibration_frames=round(1000.0 * noise_calibration_s / frame_ms),
                                tau_frames=1000.0 * noise_tau_s / frame_ms, min_snr_db=min_snr_db)
        self.calibrated = threading.Event()
        self.vad = load_silero_vad()
        self.asr = Transcriber(asr_backend, asr_model, asr_device, asr_compute_type,
                               asr_fallback_model, logger, prompt=asr_prompt)
        self.min_logprob = float(asr_min_logprob)
        self.min_logprob_short = float(asr_min_logprob_short)
        self.mic = ''
        self.frames: 'queue.Queue' = queue.Queue(maxsize=200)
        self.utterances: 'queue.Queue' = queue.Queue(maxsize=10)
        self._stop = False
        self.stream = None
        self.resampler = None
        self.threads = [threading.Thread(target=self._vad_loop, name='voice_vad', daemon=True),
                        threading.Thread(target=self._asr_loop, name='voice_asr', daemon=True)]

    def start(self):
        import sounddevice as sd
        for t in self.threads:
            t.start()
        device = _device(self.device)
        rate, channels, name = _stream_settings(sd, device, 'input', SAMPLE_RATE)
        self.resampler = Resampler(rate, SAMPLE_RATE)
        self.stream = sd.InputStream(samplerate=rate, channels=channels, dtype='float32',
                                     blocksize=round(FRAME * rate / SAMPLE_RATE),
                                     device=device, callback=self._on_audio)
        self.stream.start()
        self.mic = f'{name}, {rate} Hz'
        self.logger.info(f'[microphone] listening on {name} at {rate} Hz'
                         + (f' (resampled to {SAMPLE_RATE})' if rate != SAMPLE_RATE else ''))

    def _on_audio(self, data, _frames, _time, status):
        if status:
            self.logger.warning(f'[microphone] {status}')
        try:
            self.frames.put_nowait((data[:, 0].copy(), self.speaking()))
        except queue.Full:
            pass   # VAD thread stuck: drop rather than block PortAudio

    def _vad_loop(self):
        _lower_thread_priority(self.nice)
        active = False
        pending = np.zeros(0, dtype=np.float32)
        while not self._stop:
            try:
                chunk, overlap = self.frames.get(timeout=0.2)
            except queue.Empty:
                continue
            pending = np.concatenate([pending, self.resampler(chunk)])
            while len(pending) >= FRAME:
                audio, pending = pending[:FRAME], pending[FRAME:]
                try:
                    with self.torch.no_grad():
                        prob = self.vad(self.torch.from_numpy(audio), SAMPLE_RATE).item()
                except Exception as exc:  # noqa: BLE001
                    self.logger.warning(f'[microphone] VAD error: {exc}')
                    prob = 0.0
                voiced = prob >= self.threshold
                if not voiced and not overlap and not self.segmenter.active:
                    self.noise.update(frame_db(audio))
                    if self.noise.calibrated and not self.calibrated.is_set():
                        self.calibrated.set()
                        self.logger.info(f'[microphone] room noise floor {self.noise.floor:.1f} dBFS; '
                                         f'utterances need {self.noise.min_snr_db:.0f} dB above it')
                out = self.segmenter.push(audio, voiced, overlap)
                if self.segmenter.active != active:
                    active = self.segmenter.active
                    self.on_active(active)
                if out is not None:
                    self.vad.reset_states()
                    ok, level, snr = self.noise.passes(out[0])
                    if not ok:
                        TERM.you('...', f'{snr:.0f} dB above the room, gate '
                                        f'{self.noise.min_snr_db:.0f}: too far or too quiet, ignored')
                        self.logger.info(f'[microphone] dropped: {len(out[0]) / SAMPLE_RATE:.1f} s at '
                                         f'{level:.1f} dBFS, {snr:.1f} dB above the room '
                                         f'(< {self.noise.min_snr_db:.0f})')
                        continue
                    try:
                        self.utterances.put_nowait((*out, snr))
                    except queue.Full:
                        self.logger.warning('[microphone] ASR behind, utterance dropped')
                        TERM.error('speech recognition behind: one utterance lost')

    def _asr_loop(self):
        _lower_thread_priority(self.nice)
        while not self._stop:
            try:
                audio, overlap, snr = self.utterances.get(timeout=0.2)
            except queue.Empty:
                continue
            seconds = len(audio) / SAMPLE_RATE
            t0 = time.monotonic()
            try:
                text = self.asr(audio)
            except Exception as exc:  # noqa: BLE001
                self.logger.error(f'[asr] {exc}')
                TERM.error(f'speech recognition: {exc}')
                continue
            logprob = self.asr.last_logprob
            # in the ROS log file only (the terminal never shows the node's own voice)
            self.logger.info(f'[asr{" over own voice" if overlap else ""}] "{text}" '
                             f'({seconds:.1f} s of audio, {time.monotonic() - t0:.2f} s, '
                             f'{snr:.0f} dB above the room, logprob {logprob:.2f})')
            if text:
                self.on_text(text, overlap, asr_sure(text, logprob, self.min_logprob,
                                                     self.min_logprob_short), snr)

    def close(self):
        self._stop = True
        if self.stream is not None:
            try:
                self.stream.stop()
                self.stream.close()
            except Exception:  # noqa: BLE001
                pass

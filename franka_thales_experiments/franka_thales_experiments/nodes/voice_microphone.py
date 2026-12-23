"""Microphone with voice activity detection (10/11/2026; from the microphone node of the HRAI project, as in franka_experiments).

The sound card is read at input_rate (48 kHz) and brought to 16 kHz; Silero VAD (Silero Team 2021, ~2 MB, torch.hub
'snakers4/silero-vad') says frame by frame (512 samples, 32 ms) whether somebody speaks. An utterance starts at the first voiced
frame and ends after silence_s without voice; it goes to a temporary WAV whose path is published on /voice/recording for the
speech recognition (voice_speech). While the robot speaks (/voice/speaking) the microphone does not listen: it would hear itself.
No audio_common_msgs: the audio never leaves this process.
"""

import os
import time
import json
import threading

import numpy as np
import sounddevice as sd
import torch
from rclpy.node import Node
from scipy.signal import resample_poly
from std_msgs.msg import Bool, String

from franka_thales_experiments.utils.audio_utils import bytes_to_torch, bytes_to_wav
from franka_thales_experiments.utils.ros_utils import run_node
from franka_thales_experiments.utils.params import yaml_params

RATE, FRAME = 16000, 512  # what Silero VAD takes


class VoiceMicrophone(Node):
    def __init__(self):
        super().__init__('voice_microphone')
        par = yaml_params(self, 'voice_microphone')
        self.input_rate = int(par('input_rate'))  # a multiple of 16 kHz
        self.threshold = float(par('vad_threshold'))
        # 17/11 (Alienware lab run: many commands, not one utterance detected; nothing said why): the level the node gets and the VAD's
        # best speech probability, every level_log_s, so a deaf or too quiet microphone shows in voice.log. vad_gain_db: a digital gain on
        # what the VAD sees only (the WAV keeps its own normalisation), for a voice that comes in quiet (12/11: peak -38..-51 dBFS at 1 m)
        self.vad_gain = 10.0 ** (float(par('vad_gain_db')) / 20.0)
        # 17/11 (the user: "it must understand only who is really talking to it, not background voices"): an utterance whose peak stays
        # under min_utterance_dbfs is somebody farther away (17/11 calibration, the user at the demo place: peaks -36..-42 dBFS)
        self.min_dbfs = float(par('min_utterance_dbfs'))
        self.level_log_s = float(par('level_log_s'))
        self.lv_sq, self.lv_n, self.lv_peak, self.lv_p, self.lv_utt = 0.0, 0, 0, 0.0, 0
        # 12/11 lab (the user, 1 m from the UMM-6: 2 of 7 utterances understood): speech came at peak -38..-51 dBFS, rms -56..-65, some 30 dB
        # under what the recognizer wants. Each utterance is brought to normalize_dbfs peak (at most max_gain_db) before the WAV; None: off
        self.norm_dbfs = float(par('normalize_dbfs'))
        self.max_gain_db = float(par('max_gain_db'))
        self.silence_frames = max(1, int(round(float(par('silence_s')) * RATE / FRAME)))  # HRAI: 30 frames (0.96 s); shorter for commands
        self.min_frames = max(1, int(round(float(par('min_speech_s')) * RATE / FRAME)))  # a click or a cough is not an utterance
        self.max_frames = int(round(float(par('max_speech_s')) * RATE / FRAME))
        # Keep the start of the wake word even if voice detection fires a few frames late.
        from collections import deque
        self.pre_roll = deque(maxlen=max(0, int(round(float(par('pre_roll_s')) * RATE / FRAME))))
        device = str(par('device'))  # '' the default input; else an index or a part of the name (python3 -m sounddevice)
        assert self.input_rate % RATE == 0, 'input_rate must be a multiple of 16000'
        torch.set_num_threads(1)
        # 17/11 (Alienware lab run: the microphone silent for 30+ s, never "ready"): torch.hub.load('snakers4/silero-vad') asks GitHub for
        # the repo's default branch at EVERY start, also with the repo cached: slow or no internet = no microphone. The cached copy first,
        # loaded locally (0.03 s, no network); GitHub only when there is none
        name = str(par('model_name'))
        local = os.path.join(torch.hub.get_dir(), name.replace('/', '_') + '_master')
        if os.path.isfile(os.path.join(local, 'hubconf.py')):
            self.model, _ = torch.hub.load(repo_or_dir=local, model='silero_vad', source='local', trust_repo=True)
        else:
            self.model, _ = torch.hub.load(repo_or_dir=name, model='silero_vad', trust_repo=True)
        self.lock = threading.Lock()
        self.pending, self.speech = bytearray(), bytearray()
        self.active, self.quiet, self.voiced, self.paused = False, 0, 0, False
        self.files = []
        self.rec_pub = self.create_publisher(String, '/voice/recording', 5)
        self.active_pub = self.create_publisher(Bool, '/voice/active', 5)
        self.create_subscription(Bool, '/voice/speaking', self.on_speaking, 10)
        k = self.input_rate // RATE
        dev = (int(device) if device.isdigit() else device) if device else None
        # 17/11 (Alienware lab run: the UMM-6 gave pure digital silence, -150 dBFS, to this node and -59 dBFS of room noise to arecord on
        # the host): the UMM-6 is a STEREO capture device (FL FR) with the microphone on one channel only; channels=1 took the silent one.
        # All the device's channels (at most 2) are opened and every block uses the loudest one (log: 'channel')
        self.channels = max(1, min(2, int(sd.query_devices(dev, 'input')['max_input_channels'])))
        self.lv_ch = [0, 0]
        # 23/12 (demo videos with sound): FRANKA_MIC_RECORD=<file>: everything the microphone hears, the robot's voice included, as raw
        # 16-bit mono at the input rate; <file>.json: unix time of the first sample and the rate (scripts/make_video.py)
        self.record_path = os.environ.get('FRANKA_MIC_RECORD', '')
        self.record = open(self.record_path, 'wb') if self.record_path else None
        self.record_t0, self.record_n, self.record_next = None, 0, 0
        self.record_idx = open(self.record_path + '.csv', 'w', buffering=1) if self.record_path else None
        self.stream = sd.RawInputStream(samplerate=self.input_rate, blocksize=FRAME * k, channels=self.channels, dtype='int16', device=dev,
                                        callback=self.on_audio)
        self.stream.start()
        if self.level_log_s > 0:
            self.create_timer(self.level_log_s, self.log_level)
        self.get_logger().info(f'microphone ready ({sd.query_devices(dev, "input")["name"]}): an utterance ends after '
                               f'{self.silence_frames * FRAME / RATE:.2f} s of silence')

    def on_speaking(self, msg):
        with self.lock:
            self.paused = bool(msg.data)
            if self.paused:
                self.active, self.quiet, self.voiced = False, 0, 0
                del self.pending[:], self.speech[:]

    def on_audio(self, indata, frames, time_info, status):
        audio = np.frombuffer(indata, dtype=np.int16)
        if self.channels > 1:
            st = audio.reshape(-1, self.channels)
            c = int(np.argmax(np.abs(st.astype(np.int32)).sum(0)))
            audio = np.ascontiguousarray(st[:, c])
            self.lv_ch[min(c, 1)] += 1
        if self.record is not None:
            self.record_audio(audio)
        k = self.input_rate // RATE
        if k > 1:
            # 17/11 (Alienware): resample_poly on the int16 samples gave all zeros with this image's scipy (raw -58 dBFS, resampled -150):
            # the microphone deaf. In float, then back to int16
            audio = np.clip(resample_poly(audio.astype(np.float32), 1, k), -32768, 32767).astype(np.int16)
        done = None
        with self.lock:
            if self.paused:
                return
            self.pending.extend(audio.tobytes())
            while len(self.pending) >= 2 * FRAME:
                frame = bytes(self.pending[:2 * FRAME])
                del self.pending[:2 * FRAME]
                try:
                    x = bytes_to_torch(frame)
                    a16 = np.frombuffer(frame, np.int16).astype(np.float64)
                    self.lv_sq += float(np.dot(a16, a16))
                    self.lv_n += a16.size
                    self.lv_peak = max(self.lv_peak, int(np.max(np.abs(a16))) if a16.size else 0)
                    if self.vad_gain != 1.0:
                        x = (x * self.vad_gain).clamp(-1.0, 1.0)
                    with torch.no_grad():
                        prob = self.model(x, RATE).item()
                    self.lv_p = max(self.lv_p, prob)
                    voice = prob >= self.threshold
                except Exception as e:  # noqa: BLE001
                    self.get_logger().warn(f'VAD error: {e}', throttle_duration_sec=5.0)
                    voice = False
                if not self.active and voice:
                    self.active, self.quiet, self.voiced = True, 0, 0
                    self.active_pub.publish(Bool(data=True))
                    for old in self.pre_roll:
                        self.speech.extend(old)
                    self.pre_roll.clear()
                if not self.active:
                    self.pre_roll.append(frame)
                if self.active:
                    self.speech.extend(frame)
                    self.voiced += voice
                    self.quiet = 0 if voice else self.quiet + 1
                    if self.quiet >= self.silence_frames or len(self.speech) >= 2 * FRAME * self.max_frames:
                        if self.voiced >= self.min_frames:
                            done = bytes(self.speech)
                            self.lv_utt += 1
                        self.active = False
                        del self.speech[:]
                        self.active_pub.publish(Bool(data=False))
        if done is not None and self.min_dbfs > -100.0:
            a = np.frombuffer(done, np.int16)
            pk = 20 * np.log10(max(int(np.max(np.abs(a.astype(np.int32)))) if a.size else 1, 1) / 32768.0)
            if pk < self.min_dbfs:
                self.get_logger().info(f'utterance peak {pk:.0f} dBFS under {self.min_dbfs:.0f}: background voice, ignored')
                done = None
        if done is not None:
            a0 = np.frombuffer(done, np.int16)
            raw_peak = 20 * np.log10(max(int(np.max(np.abs(a0.astype(np.int32)))) if a0.size else 1, 1) / 32768.0)
            if self.norm_dbfs < 0.0:
                a = np.frombuffer(done, np.int16).astype(np.float32)
                peak = float(np.max(np.abs(a))) if a.size else 0.0
                if peak > 0.0:
                    g = min(10.0 ** (self.max_gain_db / 20.0), 32767.0 * 10.0 ** (self.norm_dbfs / 20.0) / peak)
                    if g > 1.0:
                        done = np.clip(a * g, -32768, 32767).astype(np.int16).tobytes()
                        self.get_logger().info(f'utterance peak {20 * np.log10(peak / 32768.0):.0f} dBFS, gain +{20 * np.log10(g):.0f} dB')
            path = bytes_to_wav(done, sample_rate=RATE)
            # 19/11: the utterance's own peak (before the gain) next to the WAV, for the recognition's quiet-and-unclear rule (voice_whisper)
            try:
                with open(path + '.peak', 'w') as fp:
                    fp.write(f'{raw_peak:.1f}')
            except OSError:
                pass
            self.files.append(path)
            self.rec_pub.publish(String(data=path))
            for old in self.files[:-20]:  # the recognition has long read them
                for p_ in (old, old + '.peak'):
                    try:
                        os.unlink(p_)
                    except OSError:
                        pass
            self.files = self.files[-20:]

    def record_audio(self, audio):
        try:
            if self.record_t0 is None:
                self.record_t0 = time.time() - audio.size / self.input_rate
                with open(self.record_path + '.json', 'w') as fp:
                    json.dump({'t0_unix': self.record_t0, 'rate': self.input_rate}, fp)
            # 23/12 (the video's sound 0.99 s early: the first second lost while the models load): the clock against the samples written,
            # four times a second; make_video.py puts silence where samples are missing
            if self.record_n >= self.record_next:
                self.record_idx.write(f'{time.time() - audio.size / self.input_rate:.4f},{self.record_n}\n')
                self.record_next = self.record_n + self.input_rate // 4
            self.record.write(audio.tobytes())
            self.record_n += audio.size
        except (OSError, ValueError) as e:   # disk full, file closed: the voice commands go on
            self.record = None
            self.get_logger().warn(f'audio recording stopped: {e}')

    def log_level(self):
        with self.lock:
            sq, n, peak, p, u, paused = self.lv_sq, self.lv_n, self.lv_peak, self.lv_p, self.lv_utt, self.paused
            self.lv_sq, self.lv_n, self.lv_peak, self.lv_p, self.lv_utt = 0.0, 0, 0, 0.0, 0
        if n == 0:
            self.get_logger().warn('microphone: NO audio in the last %.0f s%s' % (self.level_log_s, ' (paused: the robot speaking)' if paused else ''))
            return
        rms = 20 * np.log10(max(np.sqrt(sq / n), 1e-3) / 32768.0)
        self.get_logger().info(f'mic level rms {rms:.0f} dBFS, peak {20 * np.log10(max(peak, 1) / 32768.0):.0f} dBFS, '
                               f'best speech prob {p:.2f} (threshold {self.threshold:.2f}), utterances {u}'
                               + (f', channel {"L" if self.lv_ch[0] >= self.lv_ch[1] else "R"} of {self.channels}' if self.channels > 1 else ''))
        self.lv_ch = [0, 0]

    def destroy_node(self):
        try:
            self.stream.stop()
            self.stream.close()
        except Exception:  # noqa: BLE001
            pass
        if self.record is not None:
            self.record.close()
        for f in self.files:
            try:
                os.unlink(f)
            except OSError:
                pass
        super().destroy_node()


def main(args=None):
    run_node(VoiceMicrophone, args)


if __name__ == '__main__':
    main()

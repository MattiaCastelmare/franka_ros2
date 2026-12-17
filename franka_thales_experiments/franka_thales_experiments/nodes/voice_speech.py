"""Speech recognition and speech synthesis (10/11/2026; the models of the HRAI project, as the speech node of franka_experiments).

  recognition  Moonshine Small Streaming (123M, English, quantized CPU runtime): the WAV of one utterance
               (/voice/recording, from voice_microphone) -> text on /voice/transcription
  synthesis    Kokoro-82M (hexgrad; 82 M parameters, 24 kHz): the text on /voice/say is spoken on the sound card; /voice/speaking
               is true meanwhile, so that the microphone does not hear the robot. speak false, or no output device: the text is
               only logged
One process, two nodes (the two models load once); the synthesis runs in its own callback group, a long sentence does not hold
the recognition.
"""

import os
import sys
import time
import wave
from pathlib import Path

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from franka_thales_experiments.utils.params import yaml_params


class VoiceRecognition(Node):
    def __init__(self):
        super().__init__('voice_recognition')
        par = yaml_params(self, 'voice_speech')
        from moonshine_voice import ModelArch, Transcriber
        size = str(par('model_size'))
        if size != 'small':
            raise ValueError('This node uses Moonshine Small Streaming; model_size must be small.')
        root = Path(os.environ.get('FRANKA_VOICE_ENV', '/ros2_ws/src/.fr3_assets/voice'))
        model_path = Path(str(par('model_path', str(root / 'models/moonshine-small-streaming'))))
        if not model_path.is_dir():
            raise FileNotFoundError(f'Moonshine Small model missing: {model_path}')
        self.model = Transcriber(model_path=str(model_path), model_arch=ModelArch.SMALL_STREAMING,
                                 options={'max_tokens_per_second': 6.5})
        self.pub = self.create_publisher(String, '/voice/transcription', 10)
        self.create_subscription(String, '/voice/recording', self.on_recording, 5)
        # 17/11: Whisper (voice_whisper, GPU) recognises when it is alive; this Moonshine only when it is not (no heartbeat for 3 s)
        self.whisper_t = -1e9
        self.create_subscription(String, '/voice/asr_backend', lambda m: setattr(self, 'whisper_t', time.monotonic()), 5)
        self.get_logger().info(f'speech recognition ready (moonshine-small-streaming, CPU, {model_path})')

    def destroy_node(self):
        self.model.close()
        return super().destroy_node()

    def on_recording(self, msg):
        if time.monotonic() - self.whisper_t < 3.0:
            return
        path = Path(msg.data)
        if not path.exists():
            return
        try:
            started = time.perf_counter()
            with wave.open(str(path), 'rb') as w:
                if w.getnchannels() != 1 or w.getsampwidth() != 2:
                    raise ValueError('Expected mono PCM16 WAV from voice_microphone')
                rate = w.getframerate()
                audio = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(np.float32) / 32768.0
            # Keep the existing completed-utterance interface; no provisional text becomes a robot command.
            transcript = self.model.transcribe_without_streaming(audio.tolist(), sample_rate=rate)
            text = ' '.join(line.text.strip() for line in transcript.lines if line.text.strip())
            self.get_logger().info(f'ASR {1e3 * (time.perf_counter() - started):.1f} ms, audio {len(audio) / rate:.2f} s')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'recognition error: {e}')
            return
        if text:
            self.get_logger().info(f'heard: "{text}"')
            self.pub.publish(String(data=text))


class VoiceSpeaker(Node):
    def __init__(self):
        super().__init__('voice_speaker')
        par = yaml_params(self, 'voice_speech')
        self.speak, self.voice = bool(par('speak')), str(par('voice'))
        device = str(par('output_device'))
        self.device = (int(device) if device.isdigit() else device) if device else None
        self.pipeline = None
        # 12/11 lab demo: "No output device matching 'ALC287'" and a mute robot: the host's PulseAudio held the card (any sound on the
        # laptop takes it). output_dir: the answers are written there as WAV files and the HOST plays them (lab_voice.sh, paplay through
        # PulseAudio, which mixes: never busy). '' = the sound card from here, as before
        self.out_dir = str(par('output_dir'))
        if self.speak:
            try:
                # 17/11 (Alienware, /opt/voice_env of the image): the voice env's torch is the CPU build, the system torchvision is built for
                # the CUDA torch: transformers imported it and failed ("operator torchvision::nms does not exist"), the robot mute. Kokoro
                # needs no torchvision: hidden, as the Dockerfile does when it caches Kokoro
                sys.modules.setdefault('torchvision', None)
                from kokoro import KPipeline
                if self.out_dir:
                    os.makedirs(self.out_dir, exist_ok=True)
                    self.sd, self.out_rate = None, 24000
                else:
                    import sounddevice as sd
                    self.sd, self.out_rate = sd, int(sd.query_devices(self.device, 'output')['default_samplerate'])
                # 26/11: Kokoro on the CPU with at most torch_threads threads (torch's default took every core: 1.8 cores while the
                # perception starts); a sentence takes a little longer to make, the fixed ones come from the disk cache
                import torch
                torch.set_num_threads(int(par('torch_threads')))
                self.pipeline = KPipeline(lang_code=str(par('lang_code')))  # 'a' American English, the voice af_heart
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'no speech output ({e}): the answers are only logged')
        # 11/11 lab (the user: "a robotic voice"): ring modulation at robot_hz on Kokoro's voice; 0 = the plain voice
        self.robot_hz = float(par('robot_hz'))
        self.robot_mix = float(par('robot_mix'))  # 11/11: 0.5 was "too robotic" (the user)
        self.speaking_pub = self.create_publisher(Bool, '/voice/speaking', 10)
        # 17/11 (the user: "it understands fast, then it takes a while to say it"): Kokoro on the CPU took 0.8-1.1 s per sentence. The
        # robot's fixed sentences (voice_commands SAY, PHASE_SAY, its other say('...')) are made at start in the background and kept:
        # said at once. Any other sentence is made when asked, as before, and kept too
        import threading
        self.cache, self.tts_lock = {}, threading.Lock()
        self.prepare_stop = threading.Event()
        self.prepare_thread = None
        if self.pipeline is not None:
            self.prepare_thread = threading.Thread(target=self.prepare, daemon=True)
            self.prepare_thread.start()
        self.create_subscription(String, '/voice/say', self.on_say, 10, callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info('speaker ready' if self.pipeline is not None else 'speaker: text only')

    def destroy_node(self):
        # Wait for the current Kokoro inference before Python tears down the torch runtime.
        self.prepare_stop.set()
        if self.prepare_thread is not None:
            self.prepare_thread.join()
        return super().destroy_node()

    def known_sentences(self):
        import re
        try:
            from franka_thales_experiments.nodes import voice_commands as vc
            out = list(vc.SAY.values()) + list(vc.PHASE_SAY.values())
            out += list(vc.GUIDE.values()) + list(vc.GUIDE_FIXED)   # 25/11: the guidance
            out += re.findall(r"self\.say\('([^'{}]+)'\)", open(vc.__file__).read())
        except Exception:  # noqa: BLE001
            out = []
        return list(dict.fromkeys(['Ready.', 'No.', 'Yes?', 'Got it.', 'Released.', 'The gripper is closed. Please wait.', 'I have nothing to give.',
                                      # 20/11: said by handover_manager while it looks for a grasp, and the grasp results
                                      "I'm looking for a safe way to grasp it.", "I can't find a safe grasp. Please move your hand a little.",
                                      "I missed it. I'll try again.", 'I missed it.', 'I lost it.',
                                      "I can't see your hand.", 'Hold your hand out towards me.', "Thanks. I'll try again.", "I see your hand, but I can't see an object in it.",
                                      'I already have the object. Hold out your hand to take it.',
                                      # 1/12: the gripper's changes (utils/voice_parsing.py, GripperAnnouncer)
                                      'I dropped it.', 'Gripper ready.', 'Sorry, the gripper is still closed.',
                                      'You have something in your hand. Put it down first, then I will give you mine.',
                                      'Sorry, I have the object after all.'] + out))

    def prepare(self):
        # 26/11 (the user: "can everything fit in the CPU?"; measured in lab_voice CAMS=sim: voice_speech 1.84 cores in the first minutes,
        # this preparation, every run): the thread at the lowest priority (the perception and the control first) and the sentences kept on
        # disk across the runs (~/.cache/kokoro_say): after the first run nothing is made again
        try:
            import threading as _th
            os.setpriority(os.PRIO_PROCESS, _th.get_native_id(), 19)
        except Exception:  # noqa: BLE001
            pass
        t0, n = time.perf_counter(), 0
        for text in self.known_sentences():
            if self.prepare_stop.is_set():
                return
            try:
                if text not in self.cache:
                    self.cache[text] = self.make_audio(text)
                    n += 1
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'sentence not prepared ({text}): {e}')
        self.get_logger().info(f'{n} sentences prepared in {time.perf_counter() - t0:.0f} s: said at once')

    def disk_path(self, text):
        import hashlib
        key = hashlib.sha1(f'{text}|{self.voice}|{self.robot_hz}|{self.robot_mix}|{self.out_rate}'.encode()).hexdigest()[:20]
        return os.path.expanduser(f'~/.cache/kokoro_say/{key}.npy')

    def make_audio(self, text):
        """Kokoro's voice of `text` at the output rate (robot modulation, resampling, clipping), or None. 26/11: from the disk cache when
        made by an earlier run (the same text, voice, modulation and output rate)."""
        f = self.disk_path(text)
        if os.path.exists(f):
            try:
                return np.load(f)
            except Exception:  # noqa: BLE001
                pass
        audio = self._make_audio(text)
        if audio is not None:
            try:
                os.makedirs(os.path.dirname(f), exist_ok=True)
                np.save(f, audio)
            except Exception:  # noqa: BLE001
                pass
        return audio

    def _make_audio(self, text):
        from franka_thales_experiments.utils.audio_utils import extract_audio_array
        with self.tts_lock:
            audio = extract_audio_array(self.pipeline(text, voice=self.voice, speed=1, split_pattern=r'\n+'))
        if audio is None or not len(audio):
            return None
        audio = np.asarray(audio, dtype=np.float32)
        if self.robot_hz > 0.0:
            t = np.arange(len(audio)) / 24000.0
            audio = (1.0 - self.robot_mix) * audio + self.robot_mix * audio * np.sin(2.0 * np.pi * self.robot_hz * t)
            audio = audio / max(1e-6, float(np.max(np.abs(audio)))) * 0.9
        if self.out_rate != 24000:
            n = round(len(audio) * self.out_rate / 24000)
            audio = np.interp(np.linspace(0, 1, n, endpoint=False), np.linspace(0, 1, len(audio), endpoint=False), audio).astype(np.float32)
        return np.clip(audio, -1.0, 1.0)

    def on_say(self, msg):
        text = msg.data.strip()
        self.get_logger().info(f'robot: "{text}"')
        if self.pipeline is None or not text:
            return
        self.speaking_pub.publish(Bool(data=True))
        try:
            audio = self.cache.get(text)
            if audio is None:
                audio = self.make_audio(text)
                if audio is not None and len(self.cache) < 500:
                    self.cache[text] = audio
            if audio is not None and len(audio):
                if self.sd is None:  # to the host player; the microphone stays deaf for the length of the sentence (+0.3 s of player start)
                    tmp = os.path.join(self.out_dir, f'.{time.time():.3f}.wav')
                    with wave.open(tmp, 'wb') as w:
                        w.setnchannels(1)
                        w.setsampwidth(2)
                        w.setframerate(self.out_rate)
                        w.writeframes((audio * 32767).astype(np.int16).tobytes())
                    os.chmod(tmp, 0o666)
                    os.replace(tmp, os.path.join(self.out_dir, os.path.basename(tmp)[1:]))  # whole file or nothing for the player
                    time.sleep(len(audio) / self.out_rate + 0.3)
                else:
                    self.sd.play(audio, samplerate=self.out_rate, device=self.device)
                    self.sd.wait()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'speech output error: {e}')
        finally:
            self.speaking_pub.publish(Bool(data=False))


def main(args=None):
    rclpy.init(args=args)
    nodes = []
    try:
        nodes = [VoiceRecognition(), VoiceSpeaker()]
        executor = MultiThreadedExecutor()
        for n in nodes:
            executor.add_node(n)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for n in nodes:
            n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

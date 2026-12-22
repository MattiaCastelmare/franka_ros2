"""Speech recognition with Whisper large-v3-turbo on the GPU: /voice/recording (WAV) -> /voice/transcription.

Prompted with the commands ("Franka, ..."): 20 of 20 test commands understood in ~60 ms (Moonshine 15 of 20, ~270 ms).
It announces itself on /voice/asr_backend every second; the Moonshine recogniser (voice_speech) takes over when
this node is missing. Runs with the image's CUDA torch."""

import os
import re
import time
import wave

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from franka_thales_experiments.utils.params import yaml_params
from franka_thales_experiments.utils.voice_parsing import WAKE, normalise, parse

PROMPT = ('Franka, follow. Franka, grasp. Franka, take it. Franka, go home. Franka, go to work. Franka, go ready. Franka, go handover. Franka, say no. '
          'Franka, give it to me. Franka, release. Franka, gestures. Stop.')


def named_command(text):
    """The robot's name and a known command in it (not a lone command, not talk with the name)."""
    return re.search(WAKE, normalise(text)) is not None and parse(text, bare_commands=False)[0] not in (None, 'wake', 'unknown')


class VoiceWhisper(Node):
    def __init__(self):
        super().__init__('voice_whisper')
        par = yaml_params(self, 'voice_whisper')
        model_path = str(par('model_path'))
        prompt = str(par('prompt', PROMPT))
        import torch
        from transformers import WhisperForConditionalGeneration, WhisperProcessor
        if not torch.cuda.is_available():
            raise RuntimeError('no CUDA: Whisper stays off, Moonshine recognises')
        self.torch = torch
        self.proc = WhisperProcessor.from_pretrained(model_path)
        self.model = WhisperForConditionalGeneration.from_pretrained(model_path, torch_dtype=torch.float16).to('cuda').eval()
        self.model.generation_config.forced_decoder_ids = None  # language / task are given to generate(): no warning at each call
        self.prompt_ids = self.proc.get_prompt_ids(prompt, return_tensors='pt').to('cuda') if prompt else None
        self.prompt = prompt
        # Each prompted text is scored again WITHOUT the prompt (mean token log-prob given the audio only): under min_support
        # it is dropped (the prompt makes Whisper write commands out of background speech). "stop" always passes.
        self.min_support = float(par('min_support'))
        # Also dropped: a text with a repeated sentence (Whisper writing the prompt over noise), and a quiet (peak under
        # quiet_dbfs) AND unclear (support under quiet_min_support) one.
        self.drop_repeats = bool(par('drop_repeated'))
        self.quiet_dbfs = float(par('quiet_dbfs'))
        self.quiet_support = float(par('quiet_min_support'))
        # 22/12 (FR3 lab: 'Franka, follow.' from farther away dropped at -40 dBFS, support -3.12): the same for the robot's name + a command
        self.quiet_cmd_support = float(par('quiet_command_min_support'))
        tok = self.proc.tokenizer
        self.prefix = tok.convert_tokens_to_ids(['<|startoftranscript|>', '<|en|>', '<|transcribe|>', '<|notimestamps|>'])
        with torch.no_grad():  # the first run builds the kernels: here, not on the first command
            self.transcribe(np.zeros(16000, np.float32), 16000)
        self.pub = self.create_publisher(String, '/voice/transcription', 10)
        self.alive = self.create_publisher(String, '/voice/asr_backend', 10)
        self.create_timer(1.0, lambda: self.alive.publish(String(data='whisper')))
        self.alive.publish(String(data='whisper'))
        self.create_subscription(String, '/voice/recording', self.on_recording, 5)
        self.get_logger().info(f'speech recognition ready (whisper-large-v3-turbo, GPU fp16, prompt of the commands, {model_path})')

    def transcribe(self, audio, rate):
        feats = self.proc(audio, sampling_rate=rate, return_tensors='pt').input_features.to('cuda', self.torch.float16)
        with self.torch.no_grad():
            ids = self.model.generate(feats, language='en', task='transcribe', prompt_ids=self.prompt_ids, max_new_tokens=32)
        text = self.proc.batch_decode(ids, skip_special_tokens=True)[0].strip()
        if self.prompt and text.startswith(self.prompt):  # some versions give the prompt back in front of the answer
            text = text[len(self.prompt):].strip()
        return text

    def support(self, audio, rate, text):
        """Mean log-prob of the tokens of text given the audio, Whisper without the prompt (how much the sound itself says it)."""
        tok = self.proc.tokenizer
        feats = self.proc(audio, sampling_rate=rate, return_tensors='pt').input_features.to('cuda', self.torch.float16)
        ids = tok(' ' + text.strip(), add_special_tokens=False).input_ids + [tok.eos_token_id]
        dec = self.torch.tensor([self.prefix + ids], device='cuda')
        with self.torch.no_grad():
            lp = self.model(input_features=feats, decoder_input_ids=dec[:, :-1]).logits.float().log_softmax(-1)[0]
        lp = lp[len(self.prefix) - 1:].gather(1, dec[0, len(self.prefix):, None])[:, 0]
        return float(lp.mean())

    def on_recording(self, msg):
        if not os.path.exists(msg.data):
            return
        try:
            started = time.perf_counter()
            with wave.open(msg.data, 'rb') as w:
                rate = w.getframerate()
                audio = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(np.float32) / 32768.0
            text = self.transcribe(audio, rate)
            self.get_logger().info(f'ASR {1e3 * (time.perf_counter() - started):.0f} ms, audio {len(audio) / rate:.2f} s')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'recognition error: {e}')
            return
        if text and self.min_support > -1e3 and 'stop' not in text.lower():
            try:
                sup = self.support(audio, rate, text)
            except Exception as e:  # noqa: BLE001
                sup = 0.0
                self.get_logger().warn(f'support check failed ({e}): text kept')
            if sup < self.min_support:
                self.get_logger().info(f'not clear, dropped: "{text}" (support {sup:.2f} < {self.min_support:.2f})')
                return
            peak = None
            try:
                with open(msg.data + '.peak') as fp:
                    peak = float(fp.read().strip())
            except (OSError, ValueError):
                pass
            sents = [' '.join(x.lower().replace(',', ' ').split()) for x in text.replace('?', '.').replace('!', '.').split('.')]
            sents = [x for x in sents if len(x.split()) >= 2]
            if self.drop_repeats and len(sents) != len(set(sents)):
                self.get_logger().info(f'repeated, dropped (Whisper on noise): "{text}" (support {sup:.2f}, peak {peak} dBFS)')
                return
            if peak is not None and peak < self.quiet_dbfs and sup < (self.quiet_cmd_support if named_command(text) else self.quiet_support):
                self.get_logger().info(f'quiet and unclear, dropped: "{text}" (peak {peak:.0f} dBFS, support {sup:.2f})')
                return
            self.get_logger().info(f'support {sup:.2f}' + (f', peak {peak:.0f} dBFS' if peak is not None else ''))
        if text:
            self.get_logger().info(f'heard: "{text}"')
            self.pub.publish(String(data=text))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VoiceWhisper()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

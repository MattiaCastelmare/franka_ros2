#!/usr/bin/env python3

from __future__ import annotations
import warnings
warnings.filterwarnings("ignore", category=FutureWarning)
warnings.filterwarnings("ignore", category=UserWarning)

from pathlib import Path

import numpy as np
import rclpy
import sounddevice as sd
import torch

from audio_common_msgs.msg import AudioData
from kokoro import KPipeline
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.parameter import Parameter
from std_msgs.msg import String, Bool
from transformers import pipeline
import threading

from franka_experiments.utils.audio_utils import extract_audio_array


class ASRNode(Node):
    """
    Wrapper node-class for Automatic Speech Recognition system.
    """

    def __init__(self):
        super().__init__("automatic_speech_recognition_node")

        self.declare_parameter("mode", "voice")
        self.mode = self.get_parameter("mode").value
        
        # -------------------------------
        # QoS Profile
        # -------------------------------
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        qos_sub = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # -------------------------------
        # Publisher
        # -------------------------------
        self.publisher = self.create_publisher(
            String,
            "/transcription",
            qos
        )

        # -------------------------------
        # Subscriber
        # -------------------------------
        self.sub_cb_group = ReentrantCallbackGroup()

        self.subscription = self.create_subscription(
            String,
            "/recording",
            self.on_message_received,
            qos_sub,
            callback_group=self.sub_cb_group
        )

        # Text-to-speech response subscriber
        self.create_subscription(
            String,
            "/llm_response",
            self.response_callback,
            10
        )

        if self.mode == "text":
            self.input_thread = threading.Thread(
                target=self.prompt_loop,
                daemon=True
            )
            self.input_thread.start()

        # -------------------------------
        # Dynamic parameters
        # -------------------------------
        self.declare_parameter("verbose", True)
        self.declare_parameter("model_size", "base")
        self.declare_parameter("device", None)
        self.declare_parameter("online_src", True)

        self.add_on_set_parameters_callback(self.on_param_update)

        self.verbose: bool = self.get_parameter("verbose").value
        self.model_size: str = self.get_parameter("model_size").value
        self.device: str = self.get_parameter("device").value
        self.online_src: bool = self.get_parameter("online_src").value

        if not self.device:
            self.device = "cuda" if torch.cuda.is_available() else "cpu"
       
        self.model = pipeline(
            "automatic-speech-recognition",
            model=f"UsefulSensors/moonshine-{self.model_size}",
            device=self.device,
            trust_remote_code=True 
        )

        self.get_logger().info(
            "ASRNode initialized, ready to receive Wav file"
        )

    # ============================================================
    # Update script parameters
    # ============================================================
    def on_param_update(self, params):
        for param in params:
            if param.name == "verbose" and param.type_ == Parameter.Type.BOOL:
                self.verbose = param.value
                self.get_logger().info(
                    f"[ASR] Verbose - {self.verbose}"
                )
            
        return rclpy.parameter.SetParametersResult(successful=True)

    # ============================================================
    # Subscriber callback
    # ============================================================
    def on_message_received(self, msg):
        path_audio_f = Path(msg.data)

        if self.verbose:
            self.get_logger().info(
                f"[ASR] - Wav path received: {msg.data}"
            )
        
        if not self.online_src and not path_audio_f.exists():
            self.get_logger().warning(
                "[ASR] - Audio not present in the system"
            )
            return
        
        processed = self.process_message(path_audio_f)

        out_msg = String()
        out_msg.data = processed
        self.publisher.publish(out_msg)

        if self.verbose:
            self.get_logger().info(
                f"[ASR][Transcription] - {processed}\n"
            )

    # ============================================================
    # Optional terminal chat
    # ============================================================
    def prompt_loop(self):
        try:
            while rclpy.ok():
                user_input = input("\n User > ")

                if user_input.strip().lower() in ["exit", "quit"]:
                    rclpy.shutdown()
                    break

                if not user_input.strip():
                    continue

                msg = String()
                msg.data = user_input
                self.publisher.publish(msg)

        except (KeyboardInterrupt, EOFError):
            pass

    def response_callback(self, msg):
        print(f"\n :) LLM > {msg.data}")
        print("\n (: User > ", end="", flush=True)

    # ============================================================
    # Pipeline work
    # ============================================================
    def process_message(self, data: Path) -> str:
        try:
            decoded_txt = self.model(str(data)).get("text", "")

            if decoded_txt == "":
                self.get_logger().warning(
                    "[ASR][transformers] - Empty response"
                )

        except Exception as e:
            self.get_logger().error(
                f"[ASR][transformers] - Error occurred in model code: {e}"
            )
            return ""

        return decoded_txt


class SpeakersNode(Node):
    """
    Node managing robot speakers using Kokoro and sounddevice.
    """

    def __init__(self) -> None:
        super().__init__("speakers_node")

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.cb_group_sub = MutuallyExclusiveCallbackGroup()
        self.cb_group_pub = MutuallyExclusiveCallbackGroup()

        # ROS2 publisher for generated audio
        self.publisher_voice_active = self.create_publisher(
            AudioData,
            "/audio",
            qos,
            callback_group=self.cb_group_pub
        )

        self.publisher_speech_done = self.create_publisher(
            Bool,
            "/speech_done",
            qos,
            callback_group=self.cb_group_pub
        )

        # Used to pause the microphone while the robot is speaking
        self.publisher_speech_active = self.create_publisher(
            Bool,
            "/speech_active",
            qos,
            callback_group=self.cb_group_pub
        )

        self.txt_to_voice_subscriber = self.create_subscription(
            String,
            "/llm_response",
            self.vocalize_callback,
            10,
            callback_group=self.cb_group_sub
        )

        # Initialize Kokoro Pipeline
        self.pipeline = KPipeline(lang_code="b")

        self.get_logger().info(
            "[Speakers] - Ready to accept text and play audio"
        )
    
    def vocalize_callback(self, msg):
        txt = msg.data

        self.get_logger().info(
            f"[Speakers] - Generating TTS for: '{txt}'"
        )

        active_msg = Bool()
        active_msg.data = True
        self.publisher_speech_active.publish(active_msg)

        try:
            voice_output = self.pipeline(
                txt,
                voice="af_heart",
                speed=1,
                split_pattern=r"\n+"
            )

            audio_array = extract_audio_array(voice_output)

            if audio_array is not None and len(audio_array) > 0:
                audio_clipped = np.clip(audio_array, -1.0, 1.0)
                audio_int16 = (audio_clipped * 32767).astype(np.int16)
                
                msg_voice = AudioData()
                msg_voice.data = audio_int16.tobytes()
                self.publisher_voice_active.publish(msg_voice)
                
                # Play audio through the host sound device
                self.get_logger().info(
                    "[Speakers] - Playing audio on hardware..."
                )

                source_rate = 24000
                output_rate = int(sd.query_devices(kind="output")["default_samplerate"])

                if output_rate != source_rate:
                    old_x = np.linspace(0, 1, len(audio_array), endpoint=False)
                    new_length = round(len(audio_array) * output_rate / source_rate)
                    new_x = np.linspace(0, 1, new_length, endpoint=False)
                    audio_array = np.interp(new_x, old_x, audio_array).astype(np.float32)

                sd.play(audio_array, samplerate=output_rate)
                sd.wait()

                self.get_logger().info(
                    "[Speakers] - Done playing."
                )

                msg_done = Bool()
                msg_done.data = True
                self.publisher_speech_done.publish(msg_done)

            else:
                self.get_logger().error(
                    "[Speakers] - Failed to extract audio array"
                )

        except Exception as e:
            self.get_logger().error(
                f"[Speakers] - TTS or playback error: {e}"
            )

        finally:
            active_msg.data = False
            self.publisher_speech_active.publish(active_msg)


def main():
    rclpy.init()

    asr_node = ASRNode()
    speakers_node = SpeakersNode()

    executor = MultiThreadedExecutor()
    executor.add_node(asr_node)
    executor.add_node(speakers_node)

    try:
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:
        executor.shutdown()
        asr_node.destroy_node()
        speakers_node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
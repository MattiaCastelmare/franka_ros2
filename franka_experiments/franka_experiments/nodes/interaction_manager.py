#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class InteractionManager(Node):

    def __init__(self):
        super().__init__("interaction_manager")

        self.mode = "AVOIDANCE_MODE"

        self.controller_pub = self.create_publisher(
            String, "/controller_mode", 10
        )

        self.response_pub = self.create_publisher(
            String, "/llm_response", 10
        )

        self.create_subscription(
            String, "/transcription", self.voice_callback, 10
        )

        self.create_subscription(
            String, "/gesture_intent", self.gesture_callback, 10
        )

        self.get_logger().info(
            "[Interaction Manager] - Ready in AVOIDANCE_MODE"
        )

    def voice_callback(self, msg):
        text = msg.data.lower().strip()

        if "stop" in text:
            intent = "STOP"
        elif "gravity" in text or "free drive" in text:
            intent = "GRAVITY_COMPENSATION_MODE"
        elif any(word in text for word in
                 ["handover", "give me", "take this", "pass me"]):
            intent = "HANDOVER_MODE"
        elif "avoidance" in text or "avoid collisions" in text:
            intent = "AVOIDANCE_MODE"
        else:
            intent = "UNKNOWN"

        self.handle_intent(intent)

    def gesture_callback(self, msg):
        self.handle_intent(msg.data.strip().upper())

    def handle_intent(self, intent):
        responses = {
            "AVOIDANCE_MODE": "Avoidance mode activated.",
            "GRAVITY_COMPENSATION_MODE":
                "Gravity compensation mode activated.",
            "HANDOVER_MODE": "Handover mode activated.",
            "STOP": "Stopping the robot."
        }

        if intent not in responses:
            self.response_pub.publish(
                String(data="I did not understand the command.")
            )
            return

        if intent != "STOP":
            self.mode = intent

        self.controller_pub.publish(String(data=intent))
        self.response_pub.publish(String(data=responses[intent]))

        self.get_logger().info(
            f"[Interaction Manager] - Selected: {intent}"
        )


def main():
    rclpy.init()
    node = InteractionManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
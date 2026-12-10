"""Map stable MediaPipe gestures to a latched vehicle stop and compartment actions."""

import json
import time

import rclpy
from ece148_interfaces.msg import ApproachRequest, CompartmentCommand, GestureDetection
from rclpy.node import Node
from std_msgs.msg import Bool


class GestureProcessorNode(Node):
    def __init__(self) -> None:
        super().__init__("gesture_processor_node")
        self.declare_parameter("input_topic", "/gesture/detections")
        self.declare_parameter("command_topic", "/compartment/command")
        self.declare_parameter("approach_topic", "/approach/request")
        self.declare_parameter("approach_ready_topic", "/approach/ready")
        self.declare_parameter("approach_reset_topic", "/approach/reset")
        self.declare_parameter("stop_topic", "/approach/stop")
        self.declare_parameter("require_approach_ready", True)
        self.declare_parameter(
            "gesture_map_json",
            '{"victory":"STOP","closed_fist":"OPEN_BANDAID",'
            '"pointing_up":"CLOSE_BOTH","iloveyou":"OPEN_OTHER"}',
        )
        self.declare_parameter("min_confidence", 0.50)
        self.declare_parameter("stable_detections", 5)
        self.declare_parameter("cooldown_sec", 2.0)

        try:
            raw_map = json.loads(str(self.get_parameter("gesture_map_json").value))
            if not isinstance(raw_map, dict):
                raise ValueError("gesture_map_json must be a JSON object")
            self._gesture_map = {
                str(label).strip().casefold(): str(action).upper()
                for label, action in raw_map.items()
            }
        except (json.JSONDecodeError, ValueError) as exc:
            raise ValueError(f"Invalid gesture_map_json: {exc}") from exc

        allowed_actions = {"STOP", "APPROACH", "OPEN_BANDAID", "OPEN_OTHER", "CLOSE_BOTH"}
        invalid_actions = set(self._gesture_map.values()) - allowed_actions
        if invalid_actions:
            raise ValueError(f"Mapped actions must be one of {sorted(allowed_actions)}")

        self._min_confidence = float(self.get_parameter("min_confidence").value)
        self._stable_required = max(1, int(self.get_parameter("stable_detections").value))
        self._cooldown = max(0.0, float(self.get_parameter("cooldown_sec").value))
        self._require_approach_ready = bool(self.get_parameter("require_approach_ready").value)
        self._last_label = None
        self._stable_count = 0
        self._fired_label = None
        self._waiting_ready_label = None
        self._approach_latched = False
        self._stop_latched = False
        self._approach_ready = False
        self._last_command_time = 0.0
        self._command_id = 0

        self._publisher = self.create_publisher(
            CompartmentCommand, str(self.get_parameter("command_topic").value), 10
        )
        self._approach_pub = self.create_publisher(
            ApproachRequest, str(self.get_parameter("approach_topic").value), 10
        )
        self._stop_pub = self.create_publisher(Bool, str(self.get_parameter("stop_topic").value), 10)
        self.create_subscription(
            GestureDetection, str(self.get_parameter("input_topic").value), self._on_detection, 10
        )
        self.create_subscription(
            Bool, str(self.get_parameter("approach_ready_topic").value), self._on_ready, 10
        )
        self.create_subscription(
            Bool, str(self.get_parameter("approach_reset_topic").value), self._on_reset, 10
        )
        self.get_logger().info(f"Gesture actions configured: {self._gesture_map}")

    def _on_ready(self, msg: Bool) -> None:
        self._approach_ready = bool(msg.data) or self._stop_latched

    def _on_reset(self, msg: Bool) -> None:
        if not msg.data:
            return
        self._approach_latched = False
        self._stop_latched = False
        self._approach_ready = False
        self._last_label = None
        self._stable_count = 0
        self._fired_label = None
        self._waiting_ready_label = None
        stop = Bool()
        stop.data = False
        self._stop_pub.publish(stop)
        self._publish_approach(None, False, "operator_reset")
        self.get_logger().warning("Victory stop reset by operator")

    def _on_detection(self, msg: GestureDetection) -> None:
        label = msg.label.strip().casefold()
        if not label or msg.confidence < self._min_confidence:
            self._last_label = None
            self._stable_count = 0
            self._fired_label = None
            self._waiting_ready_label = None
            self._publish_approach(
                msg,
                self._approach_latched,
                "approach_locked" if self._approach_latched else "gesture_not_confirmed",
            )
            return

        if label == self._last_label:
            self._stable_count += 1
        else:
            self._last_label = label
            self._stable_count = 1
            self._fired_label = None
            self._waiting_ready_label = None

        action = self._gesture_map.get(label)
        if action == "STOP" and self._stable_count >= self._stable_required:
            self._stop_latched = True
            self._approach_ready = True
            stop = Bool()
            stop.data = True
            self._stop_pub.publish(stop)
            self._publish_approach(msg, False, "victory_stop")
            if self._fired_label != label:
                self.get_logger().warning("Stable Victory sign: vehicle stop latched")
            self._fired_label = label
            return

        if action == "APPROACH" and self._stable_count >= self._stable_required:
            self._approach_latched = True
            self._publish_approach(msg, True, "approach_lock")
            self._fired_label = label
            return

        self._publish_approach(
            msg,
            self._approach_latched,
            "approach_locked" if self._approach_latched else "gesture_not_confirmed",
        )

        if action is None or action in {"STOP", "APPROACH"} or self._stable_count < self._stable_required:
            return
        if self._require_approach_ready and not (self._approach_ready or self._stop_latched):
            if self._waiting_ready_label != label:
                self.get_logger().info(
                    f"Waiting for Victory stop before executing {msg.label!r}"
                )
                self._waiting_ready_label = label
            return
        if self._fired_label == label:
            return
        now = time.monotonic()
        if now - self._last_command_time < self._cooldown:
            return

        command = CompartmentCommand()
        command.header = msg.header
        self._command_id += 1
        command.command_id = self._command_id
        command.action = action
        self._publisher.publish(command)
        self._last_command_time = now
        self._fired_label = label
        self._waiting_ready_label = None
        self.get_logger().info(f"Stable gesture {msg.label!r} -> {action}")

    def _publish_approach(self, detection, active: bool, reason: str) -> None:
        request = ApproachRequest()
        if detection is not None:
            request.header = detection.header
        else:
            request.header.stamp = self.get_clock().now().to_msg()
        request.active = active
        request.reason = reason
        self._approach_pub.publish(request)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GestureProcessorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

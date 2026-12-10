"""Arbitrate drive sources and hold a Victory-triggered stop until reset."""

import time

import rclpy
from ece148_interfaces.msg import DonkeycarDriveCommand
from rclpy.node import Node
from std_msgs.msg import Bool


class DriveArbiterNode(Node):
    def __init__(self) -> None:
        super().__init__("drive_arbiter_node")
        self.declare_parameter("navigation_topic", "/navigation/drive_command")
        self.declare_parameter("approach_topic", "/approach/drive_command")
        self.declare_parameter("output_topic", "/donkeycar/drive_command")
        self.declare_parameter("stop_topic", "/approach/stop")
        self.declare_parameter("reset_topic", "/approach/reset")
        self.declare_parameter("command_timeout_sec", 0.5)
        self._timeout = max(0.1, float(self.get_parameter("command_timeout_sec").value))
        self._commands = {"gps_ping_navigation": None, "person_approach": None}
        self._stop_latched = False
        self._publisher = self.create_publisher(
            DonkeycarDriveCommand, str(self.get_parameter("output_topic").value), 10
        )
        self.create_subscription(
            DonkeycarDriveCommand,
            str(self.get_parameter("navigation_topic").value),
            self._on_navigation,
            10,
        )
        self.create_subscription(
            DonkeycarDriveCommand,
            str(self.get_parameter("approach_topic").value),
            self._on_approach,
            10,
        )
        self.create_subscription(
            Bool, str(self.get_parameter("stop_topic").value), self._on_stop, 10
        )
        self.create_subscription(
            Bool, str(self.get_parameter("reset_topic").value), self._on_reset, 10
        )
        self.create_timer(0.05, self._update)
        self.get_logger().info("Drive arbiter ready; waiting for drive commands")

    def _store(self, mode: str, msg: DonkeycarDriveCommand) -> None:
        self._commands[mode] = (msg, time.monotonic())

    def _on_navigation(self, msg: DonkeycarDriveCommand) -> None:
        if msg.mode == "gps_ping_navigation":
            self._store("gps_ping_navigation", msg)

    def _on_approach(self, msg: DonkeycarDriveCommand) -> None:
        if msg.mode == "person_approach":
            self._store("person_approach", msg)

    def _on_stop(self, msg: Bool) -> None:
        if msg.data and not self._stop_latched:
            self._stop_latched = True
            self.get_logger().warning("Victory stop latched; GPS commands will be ignored")
        elif not msg.data:
            self._stop_latched = False

    def _on_reset(self, msg: Bool) -> None:
        if msg.data and self._stop_latched:
            self._stop_latched = False
            self._commands = {"gps_ping_navigation": None, "person_approach": None}
            self.get_logger().warning("Victory stop cleared by operator reset")

    def _update(self) -> None:
        if self._stop_latched:
            # person_approach is an accepted active mode in the TCP bridge; zero
            # throttle keeps Donkeycar in ROS override instead of releasing GPS.
            self._publish(True, 0.0, 0.0, "person_approach")
            return

        for mode in ("person_approach", "gps_ping_navigation"):
            item = self._commands[mode]
            if item is None:
                continue
            msg, received_at = item
            if not msg.enabled:
                if mode == "person_approach":
                    self._commands[mode] = None
                continue
            if time.monotonic() - received_at > self._timeout:
                self._publish(True, msg.steering, 0.0, mode)
            else:
                self._publish(True, msg.steering, msg.throttle, mode)
            return
        self._publish(False, 0.0, 0.0, "")

    def _publish(self, enabled: bool, steering: float, throttle: float, mode: str) -> None:
        output = DonkeycarDriveCommand()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = "base_link"
        output.enabled = enabled
        output.steering = steering
        output.throttle = throttle
        output.mode = mode
        self._publisher.publish(output)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DriveArbiterNode()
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

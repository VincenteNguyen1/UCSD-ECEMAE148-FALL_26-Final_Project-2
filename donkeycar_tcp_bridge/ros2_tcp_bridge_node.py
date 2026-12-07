"""Forward ROS DonkeycarDriveCommand messages to Donkeycar over TCP.

Run inside the ROS 2 container. The default listener is loopback-only, which
works when the container uses Docker's host network mode.
"""

import json
import math
import socket
import threading
import time

import rclpy
from ece148_interfaces.msg import DonkeycarDriveCommand
from rclpy.node import Node


ACTIVE_MODES = {"person_approach", "gps_ping_navigation"}


class Ros2TcpBridge(Node):
    def __init__(self):
        super().__init__("donkeycar_tcp_bridge")
        self.declare_parameter("listen_host", "127.0.0.1")
        self.declare_parameter("listen_port", 8765)
        self.declare_parameter("command_timeout_sec", 0.5)
        self.declare_parameter("publish_rate_hz", 20.0)

        host = str(self.get_parameter("listen_host").value)
        port = int(self.get_parameter("listen_port").value)
        self._command_timeout = max(0.1, float(self.get_parameter("command_timeout_sec").value))
        rate = max(1.0, float(self.get_parameter("publish_rate_hz").value))

        self._lock = threading.Lock()
        self._clients = set()
        self._command = {
            "enabled": False,
            "steering": 0.0,
            "throttle": 0.0,
            "mode": "",
        }
        self._last_command_at = 0.0
        self._closed = threading.Event()

        self._server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._server.bind((host, port))
        self._server.listen(4)
        self._server.settimeout(0.5)
        self._accept_thread = threading.Thread(target=self._accept_clients, daemon=True)
        self._accept_thread.start()

        self.create_subscription(
            DonkeycarDriveCommand,
            "/donkeycar/drive_command",
            self._on_command,
            10,
        )
        self._timer = self.create_timer(1.0 / rate, self._broadcast_command)
        self.get_logger().info(f"TCP bridge listening on {host}:{port}")

    def _accept_clients(self):
        while not self._closed.is_set():
            try:
                client, address = self._server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            client.settimeout(0.1)
            with self._lock:
                self._clients.add(client)
            self.get_logger().info(f"Donkeycar TCP client connected: {address}")

    def _on_command(self, msg):
        steering = float(msg.steering)
        throttle = float(msg.throttle)
        mode = str(msg.mode)
        enabled = bool(msg.enabled) and mode in ACTIVE_MODES

        if not (math.isfinite(steering) and math.isfinite(throttle)):
            self.get_logger().warning("Ignoring non-finite Donkeycar drive command")
            return

        command = {
            "enabled": enabled,
            "steering": max(-1.0, min(1.0, steering)),
            "throttle": max(-1.0, min(1.0, throttle)) if enabled else 0.0,
            "mode": mode,
        }
        with self._lock:
            self._command = command
            self._last_command_at = time.monotonic()

    def _broadcast_command(self):
        now = time.monotonic()
        with self._lock:
            command = dict(self._command)
            last_command_at = self._last_command_at
            clients = list(self._clients)

        if command["enabled"] and now - last_command_at > self._command_timeout:
            # Keep autonomous takeover latched, but remove throttle on stale ROS input.
            command["throttle"] = 0.0

        payload = (json.dumps(command, separators=(",", ":")) + "\n").encode("utf-8")
        for client in clients:
            try:
                client.sendall(payload)
            except OSError:
                self._remove_client(client)

    def _remove_client(self, client):
        with self._lock:
            self._clients.discard(client)
        try:
            client.close()
        except OSError:
            pass

    def destroy_node(self):
        self._closed.set()
        try:
            self._server.close()
        except OSError:
            pass
        with self._lock:
            clients = list(self._clients)
        for client in clients:
            self._remove_client(client)
        self._accept_thread.join(timeout=1.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Ros2TcpBridge()
        rclpy.spin(node)
    except OSError as exc:
        if node is not None:
            node.get_logger().error(f"Could not start TCP bridge: {exc}")
        else:
            print(f"Could not start TCP bridge: {exc}")
        raise
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

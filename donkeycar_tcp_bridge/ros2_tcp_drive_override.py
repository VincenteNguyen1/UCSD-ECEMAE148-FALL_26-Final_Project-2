"""Donkeycar part that receives ROS drive commands over a local TCP socket.

This module uses only the Python standard library, so it can run in the Pi's
Donkeycar environment without importing rclpy or ROS packages.
"""

import json
import socket
import threading
import time


ACTIVE_MODES = {"person_approach", "gps_ping_navigation"}


class Ros2DriveOverride:
    """Override Donkeycar steering/throttle when an active ROS command arrives.

    Before any active ROS command, and after an explicit disabled command, the
    original Donkeycar values pass through. If an active command becomes stale
    or the TCP connection drops, throttle is forced to zero until an explicit
    disabled command arrives.
    """

    def __init__(self, host="127.0.0.1", port=8765, timeout_sec=0.5, reconnect_sec=0.5):
        self.host = str(host)
        self.port = int(port)
        self.timeout_sec = max(0.1, float(timeout_sec))
        self.reconnect_sec = max(0.1, float(reconnect_sec))
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._active = False
        self._last_message = None
        self._last_received_at = 0.0
        self._socket = None
        self._thread = threading.Thread(target=self._receive_loop, daemon=True)
        self._thread.start()

    def _receive_loop(self):
        while not self._stop.is_set():
            connection = None
            try:
                connection = socket.create_connection((self.host, self.port), timeout=1.0)
                connection.settimeout(0.5)
                with self._lock:
                    self._socket = connection
                buffer = b""
                while not self._stop.is_set():
                    try:
                        chunk = connection.recv(4096)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break
                    buffer += chunk
                    while b"\n" in buffer:
                        line, buffer = buffer.split(b"\n", 1)
                        if line:
                            self._handle_message(line)
            except OSError:
                pass
            finally:
                with self._lock:
                    if self._socket is connection:
                        self._socket = None
                if connection is not None:
                    try:
                        connection.close()
                    except OSError:
                        pass
            self._stop.wait(self.reconnect_sec)

    def _handle_message(self, line):
        try:
            message = json.loads(line.decode("utf-8"))
            mode = str(message["mode"])
            enabled = bool(message["enabled"]) and mode in ACTIVE_MODES
            steering = float(message["steering"])
            throttle = float(message["throttle"])
            if not (-1.0 <= steering <= 1.0 and -1.0 <= throttle <= 1.0):
                return
        except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError):
            return

        with self._lock:
            if enabled:
                self._active = True
                self._last_message = (steering, throttle)
                self._last_received_at = time.monotonic()
            else:
                self._active = False
                self._last_message = None
                self._last_received_at = time.monotonic()

    def run(self, steering, throttle):
        with self._lock:
            active = self._active
            command = self._last_message
            received_at = self._last_received_at

        if not active or command is None:
            return steering, throttle
        if time.monotonic() - received_at > self.timeout_sec:
            return command[0], 0.0
        return command

    def shutdown(self):
        self._stop.set()
        with self._lock:
            connection = self._socket
            self._socket = None
        if connection is not None:
            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                connection.close()
            except OSError:
                pass
        if self._thread.is_alive():
            self._thread.join(timeout=1.5)

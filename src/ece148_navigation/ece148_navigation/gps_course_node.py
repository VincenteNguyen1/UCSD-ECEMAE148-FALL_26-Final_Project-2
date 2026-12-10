"""Estimate yaw from GPS course and keep the last estimate fresh while stopped."""

import math
import time
from typing import Optional, Tuple

import rclpy
from ece148_interfaces.msg import VehicleHeading
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

EARTH_RADIUS_M = 6371008.8


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class GpsCourseNode(Node):
    """Estimate course over ground after a straight baseline, then republish it.

    GPS cannot determine vehicle orientation while it is stationary. After a
    course is established, the cached yaw is republished with each fresh GPS
    fix so navigation does not incorrectly consider a stopped vehicle's
    heading stale every five seconds.
    """

    def __init__(self) -> None:
        super().__init__("gps_course_node")
        self.declare_parameter("fix_topic", "/gps/fix")
        self.declare_parameter("heading_topic", "/gps/heading")
        self.declare_parameter("min_baseline_m", 2.0)
        self.declare_parameter("max_fix_interval_sec", 15.0)
        self.declare_parameter("heading_smoothing_alpha", 0.35)
        self._baseline = max(0.5, float(self.get_parameter("min_baseline_m").value))
        self._max_interval = max(2.0, float(self.get_parameter("max_fix_interval_sec").value))
        self._alpha = min(1.0, max(0.05, float(self.get_parameter("heading_smoothing_alpha").value)))
        self._anchor: Optional[Tuple[float, float, float]] = None
        self._last_fix: Optional[Tuple[float, float, float]] = None
        self._last_heading: Optional[float] = None
        self._last_wait_log = 0.0

        self._publisher = self.create_publisher(
            VehicleHeading, str(self.get_parameter("heading_topic").value), 10
        )
        self.create_subscription(
            NavSatFix, str(self.get_parameter("fix_topic").value), self._on_fix, 10
        )
        self.get_logger().info(
            f"Waiting for a {self._baseline:.1f} m GPS movement baseline to initialize course"
        )

    @staticmethod
    def _local_delta(anchor: Tuple[float, float, float], lat: float, lon: float):
        mean_lat = math.radians((anchor[0] + lat) / 2.0)
        east = EARTH_RADIUS_M * math.radians(lon - anchor[1]) * math.cos(mean_lat)
        north = EARTH_RADIUS_M * math.radians(lat - anchor[0])
        return east, north

    def _publish_heading(self, stamp, yaw: float) -> None:
        heading = VehicleHeading()
        # Use the current fix timestamp: the yaw estimate is held while the
        # vehicle is stationary, but its supporting GPS stream is still live.
        heading.header.stamp = stamp
        heading.header.frame_id = "gps_local_enu"
        heading.yaw_rad = float(yaw)
        self._publisher.publish(heading)

    def _on_fix(self, msg: NavSatFix) -> None:
        valid = (
            msg.status.status >= 0
            and math.isfinite(msg.latitude)
            and math.isfinite(msg.longitude)
            and -90.0 <= msg.latitude <= 90.0
            and -180.0 <= msg.longitude <= 180.0
        )
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if not valid or stamp <= 0.0:
            self._anchor = None
            self._last_fix = None
            self._last_heading = None
            return

        current = (float(msg.latitude), float(msg.longitude), float(stamp))
        if self._last_fix is None:
            self._anchor = current
            self._last_fix = current
            return

        interval = stamp - self._last_fix[2]
        if interval <= 0.0:
            return
        if interval > self._max_interval:
            # A long GPS outage means the vehicle may have been repositioned;
            # require a new course baseline instead of trusting old yaw.
            self._anchor = current
            self._last_fix = current
            self._last_heading = None
            return

        if self._anchor is None:
            self._anchor = current

        east, north = self._local_delta(self._anchor, current[0], current[1])
        distance = math.hypot(east, north)
        if distance >= self._baseline:
            measured = math.atan2(east, north)
            if self._last_heading is None:
                self._last_heading = measured
                self.get_logger().info(
                    f"GPS course initialized: yaw={self._last_heading:.3f} rad over {distance:.1f} m"
                )
            else:
                delta = wrap_angle(measured - self._last_heading)
                self._last_heading = wrap_angle(self._last_heading + self._alpha * delta)
            self._anchor = current
        elif self._last_heading is None:
            now = time.monotonic()
            if now - self._last_wait_log >= 5.0:
                self.get_logger().info(
                    f"Waiting for straight GPS movement: {distance:.1f}/{self._baseline:.1f} m"
                )
                self._last_wait_log = now

        self._last_fix = current
        if self._last_heading is not None:
            self._publish_heading(msg.header.stamp, self._last_heading)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GpsCourseNode()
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

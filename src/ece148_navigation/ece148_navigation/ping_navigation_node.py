"""Drive toward a fresh VAST ping using GPS position and GPS course."""

import math
import time
from typing import Optional

import rclpy
from ece148_interfaces.msg import DonkeycarDriveCommand, PingGoal, VehicleHeading
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

EARTH_RADIUS_M = 6371008.8


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    lat1, lat2 = math.radians(lat1), math.radians(lat2)
    dlat = lat2 - lat1
    dlon = math.radians(lon2 - lon1)
    a = math.sin(dlat / 2.0) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2.0) ** 2
    return 2.0 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(a)))


def local_enu_m(lat: float, lon: float, goal_lat: float, goal_lon: float):
    """Project a nearby coordinate to east/north meters from the current fix."""
    lat0 = math.radians(lat)
    east = EARTH_RADIUS_M * math.radians(goal_lon - lon) * math.cos(lat0)
    north = EARTH_RADIUS_M * math.radians(goal_lat - lat)
    return east, north


class PingNavigationNode(Node):
    """A conservative waypoint controller with live ROS parameters.

    Freshness is measured from message receipt on a monotonic clock, avoiding
    rejections caused by the phone, Pi, and ROS wall clocks disagreeing.
    """

    def __init__(self) -> None:
        super().__init__("ping_navigation_node")
        self.declare_parameter("fix_topic", "/gps/fix")
        self.declare_parameter("goal_topic", "/ping/goal")
        self.declare_parameter("target_topic", "/navigation/target_enu")
        self.declare_parameter("status_topic", "/navigation/status")
        self.declare_parameter("heading_topic", "/gps/heading")
        self.declare_parameter("drive_topic", "/navigation/drive_command")
        self.declare_parameter("max_goal_distance_m", 50.0)
        self.declare_parameter("max_fix_age_sec", 2.5)
        self.declare_parameter("max_goal_age_sec", 120.0)
        self.declare_parameter("max_heading_age_sec", 5.0)
        self.declare_parameter("allow_motion", False)
        self.declare_parameter("arrival_distance_m", 1.0)
        # These were the team's latest bench-test tuning values. Motion remains
        # disabled by default; enable it only for a supervised outdoor test.
        self.declare_parameter("forward_throttle", -0.1)
        self.declare_parameter("steering_gain", 0.7)
        self.declare_parameter("steering_sign", 1.0)
        self.declare_parameter("max_abs_steering", 0.5)

        self._fix: Optional[NavSatFix] = None
        self._fix_received_at: Optional[float] = None
        self._last_fix_stamp_ns: Optional[int] = None
        self._goal: Optional[PingGoal] = None
        self._goal_received_at: Optional[float] = None
        self._heading: Optional[VehicleHeading] = None
        self._heading_received_at: Optional[float] = None
        self._last_status = ""

        self._target_pub = self.create_publisher(
            PointStamped, str(self.get_parameter("target_topic").value), 10
        )
        self._status_pub = self.create_publisher(
            String, str(self.get_parameter("status_topic").value), 10
        )
        self._drive_pub = self.create_publisher(
            DonkeycarDriveCommand, str(self.get_parameter("drive_topic").value), 10
        )
        self.create_subscription(
            NavSatFix, str(self.get_parameter("fix_topic").value), self._on_fix, 10
        )
        self.create_subscription(
            PingGoal, str(self.get_parameter("goal_topic").value), self._on_goal, 10
        )
        self.create_subscription(
            VehicleHeading,
            str(self.get_parameter("heading_topic").value),
            self._on_heading,
            10,
        )
        self.create_timer(0.2, self._update)
        self.get_logger().info(
            "GPS ping navigation started; allow_motion="
            f"{bool(self.get_parameter('allow_motion').value)} (default false)"
        )

    def _allow_motion(self) -> bool:
        # Read the ROS parameter each cycle. The old implementation copied it
        # into a Python attribute once, so ros2 param set appeared to succeed
        # but never changed the controller's actual behavior.
        return bool(self.get_parameter("allow_motion").value)

    def _on_fix(self, msg: NavSatFix) -> None:
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        coordinates_valid = (
            math.isfinite(msg.latitude)
            and math.isfinite(msg.longitude)
            and -90.0 <= msg.latitude <= 90.0
            and -180.0 <= msg.longitude <= 180.0
        )
        if msg.status.status < 0 or not coordinates_valid or stamp_ns <= 0:
            self._fix = None
            self._fix_received_at = None
            return

        # Do not make an old repeated message look fresh just because it was
        # received again. A genuinely new NMEA fix advances its ROS timestamp.
        if self._last_fix_stamp_ns is not None and stamp_ns <= self._last_fix_stamp_ns:
            return
        self._last_fix_stamp_ns = stamp_ns
        self._fix = msg
        self._fix_received_at = time.monotonic()

    def _on_goal(self, msg: PingGoal) -> None:
        if not (
            math.isfinite(msg.latitude)
            and math.isfinite(msg.longitude)
            and -90.0 <= msg.latitude <= 90.0
            and -180.0 <= msg.longitude <= 180.0
        ):
            self._goal = None
            self._goal_received_at = None
            self._publish_status("rejected: ping has invalid coordinates")
            return
        self._goal = msg
        self._goal_received_at = time.monotonic()
        self._last_status = ""
        self.get_logger().info(
            f"Received ping goal lat={msg.latitude:.6f}, lon={msg.longitude:.6f}"
        )

    def _on_heading(self, msg: VehicleHeading) -> None:
        if not math.isfinite(msg.yaw_rad):
            return
        self._heading = msg
        self._heading_received_at = time.monotonic()

    def _publish_status(self, text: str) -> None:
        if text == self._last_status:
            return
        status = String()
        status.data = text
        self._status_pub.publish(status)
        self._last_status = text
        self.get_logger().info(text)

    def _publish_drive(self, enabled: bool, steering: float = 0.0, throttle: float = 0.0) -> None:
        command = DonkeycarDriveCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base_link"
        command.enabled = enabled
        command.steering = float(steering)
        command.throttle = float(throttle)
        command.mode = "gps_ping_navigation"
        self._drive_pub.publish(command)

    def _hold_or_release(self) -> None:
        """Hold zero throttle in autonomous mode; otherwise release the arbiter."""
        if self._allow_motion():
            self._publish_drive(True, 0.0, 0.0)
        else:
            self._publish_drive(False)

    def _update(self) -> None:
        now_mono = time.monotonic()
        allow_motion = self._allow_motion()

        if self._goal is None or self._goal_received_at is None:
            self._hold_or_release()
            self._publish_status("waiting: no ping goal")
            return

        max_goal_age = max(1.0, float(self.get_parameter("max_goal_age_sec").value))
        goal_age = now_mono - self._goal_received_at
        if goal_age > max_goal_age:
            self._goal = None
            self._goal_received_at = None
            self._hold_or_release()
            self._publish_status(
                f"rejected: ping expired {goal_age:.0f}s after ROS received it; send a new ping"
            )
            return

        max_fix_age = max(0.5, float(self.get_parameter("max_fix_age_sec").value))
        if self._fix is None or self._fix_received_at is None:
            self._hold_or_release()
            self._publish_status("waiting: no valid GPS fix")
            return
        fix_age = now_mono - self._fix_received_at
        if fix_age > max_fix_age:
            self._hold_or_release()
            self._publish_status(f"waiting: GPS fix is {fix_age:.1f}s old")
            return

        distance = haversine_m(
            self._fix.latitude,
            self._fix.longitude,
            self._goal.latitude,
            self._goal.longitude,
        )
        max_distance = max(1.0, float(self.get_parameter("max_goal_distance_m").value))
        if distance > max_distance:
            self._goal = None
            self._goal_received_at = None
            self._hold_or_release()
            self._publish_status(
                f"rejected: goal is {distance:.1f} m away (limit {max_distance:.1f} m)"
            )
            return

        east, north = local_enu_m(
            self._fix.latitude,
            self._fix.longitude,
            self._goal.latitude,
            self._goal.longitude,
        )
        target = PointStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = "gps_local_enu"
        target.point.x = east
        target.point.y = north
        target.point.z = 0.0
        self._target_pub.publish(target)

        arrival_distance = max(0.0, float(self.get_parameter("arrival_distance_m").value))
        if distance <= arrival_distance:
            self._hold_or_release()
            self._publish_status(f"arrived: ping location is {distance:.2f} m away")
            return

        if not allow_motion:
            self._publish_drive(False)
            self._publish_status(f"goal projected: {distance:.1f} m away; drive disabled")
            return

        max_heading_age = max(0.5, float(self.get_parameter("max_heading_age_sec").value))
        if self._heading is None or self._heading_received_at is None:
            self._publish_drive(True, 0.0, 0.0)
            self._publish_status("waiting: GPS course has not initialized")
            return
        heading_age = now_mono - self._heading_received_at
        if heading_age > max_heading_age:
            self._publish_drive(True, 0.0, 0.0)
            self._publish_status(f"waiting: GPS heading is {heading_age:.1f}s old")
            return

        bearing = math.atan2(east, north)
        heading_error = (bearing - float(self._heading.yaw_rad) + math.pi) % (2.0 * math.pi) - math.pi
        steering_gain = float(self.get_parameter("steering_gain").value)
        steering_sign = float(self.get_parameter("steering_sign").value)
        max_steering = abs(float(self.get_parameter("max_abs_steering").value))
        throttle = float(self.get_parameter("forward_throttle").value)
        steering = max(-max_steering, min(max_steering, steering_sign * steering_gain * heading_error))
        self._publish_drive(True, steering, throttle)
        self._publish_status(
            f"navigating to ping: {distance:.1f} m; bearing error {math.degrees(heading_error):.1f} deg"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PingNavigationNode()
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

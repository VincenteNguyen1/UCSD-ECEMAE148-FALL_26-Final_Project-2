# ROS 2 to Donkeycar TCP bridge

This bridge connects the ROS 2 container to `GPSCAR` running on the Pi host.
The ROS side subscribes to `/donkeycar/drive_command` and streams JSON lines
over TCP. The Donkeycar part uses only Python's standard library and does not
need `rclpy` installed on the host.

## Requirements

- The ROS container must use host networking (`--network host`). The current
  `ece148_ros2_NEW` container was created that way.
- `GPSCAR/manage.py` runs on the Pi host.
- `ece148_interfaces` is built in the ROS workspace.

## Install into the project

Copy `ros2_tcp_bridge_node.py` into the ROS workspace's
`donkeycar_integration` directory. Copy `ros2_tcp_drive_override.py` into the
same directory as `GPSCAR/manage.py`.

In `GPSCAR/manage.py`, import the Donkeycar part with the other imports:

```python
from ros2_tcp_drive_override import Ros2DriveOverride
```

Immediately after the existing `DriveMode` part, and before the optional
`TwoWheelSteeringThrottle` part and `add_drivetrain`, add:

```python
    V.add(
        Ros2DriveOverride(),
        inputs=['steering', 'throttle'],
        outputs=['steering', 'throttle'],
    )
```

This places the override after Donkeycar chooses its normal steering and
throttle, but before those values go to the drivetrain.

## Start for a stationary, wheels-raised connection check

Keep the VESC disarmed and the wheels raised. Start the NTRIP client and ROS
nodes as usual. In the ROS container, source the environment and run:

```bash
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
python3 /ws/donkeycar_integration/ros2_tcp_bridge_node.py
```

Start `GPSCAR` only after the bridge reports that it is listening. When its
`Ros2DriveOverride` part connects, the bridge logs a TCP client connection.
The ROS bridge itself should appear as the subscriber to this topic:

```bash
ros2 topic info /donkeycar/drive_command
```

Expect one subscriber when the TCP bridge is running. The separate Donkeycar
connection is confirmed by the bridge log line `Donkeycar TCP client connected`.
Keep the navigation node's motion disabled during this connection check.

## Command and timeout behavior

- Only enabled `gps_ping_navigation` and `person_approach` messages override
  Donkeycar's existing steering and throttle.
- Disabled or unrelated-mode messages release the override and pass through the
  normal Donkeycar values.
- If enabled commands stop arriving, the bridge and Donkeycar part force
  throttle to zero. They do not invent a steering correction.
- TCP binds to `127.0.0.1` by default because host networking shares the Pi's
  loopback interface with the container.

Do not enable vehicle motion until the bridge connection, command values, and
physical stop behavior have been reviewed with the car secured and supervised.

# ECE-148 Emergency Response Car — Presentation Runbook

This guide starts the team’s ROS 2 system on the Raspberry Pi 5 and describes a supervised presentation run. It reflects the current split-container setup: `ece148_ros2_NEW` runs camera, GPS, ping, navigation, arbiter, and TCP bridge nodes; `ece148_ros2_servo` runs the Arduino Mega servo node. Donkeycar and the NTRIP client run on the Pi host.

## Current behavior and limits

- A VAST ping supplies a coarse GPS destination. Phone GPS accuracy has varied substantially (including a reported 39 m), so it does not reliably pinpoint a person or guide the last few meters.
- GPS course is estimated from motion. After a cold start, the car must be rolled straight about 2 m with drive power disabled before the course node can initialize.
- A stable **Victory** gesture latches a zero-throttle stop. It blocks GPS from taking over again until an operator resets the stop.
- After the stop, the gesture processor allows compartment commands: **Closed Fist** opens the Bandaid compartment, **I Love You** opens the other compartment, and **Pointing Up** closes both.
- Bandaid is Servo 1. The current reversed direction is set at node launch with open angle 60° and closed angle 150°. If those directions are mechanically wrong, adjust the endpoints carefully; do not reverse the servo power wires.
- The steering response has not yet been demonstrated as reliable: navigation has produced nonzero steering messages, while the car was reported to turn in circles without the front tires visibly steering. Do not run an autonomous driving demonstration until the front tires respond to both Donkeycar manual steering and a zero-throttle ROS steering command.

## Container and host roles

| Where | Processes |
| --- | --- |
| Pi host | NTRIP client (`~/ntrip-example`), Donkeycar (`~/GPSCAR`) |
| `ece148_ros2_NEW` container | GPS bridge, VAST ping, GPS course, navigation, drive arbiter, ROS/TCP bridge, OAK camera, gesture inference, gesture processor |
| `ece148_ros2_servo` container | Mega servo node only |

Keep ROS environment settings identical in both containers:

```bash
export ROS_DOMAIN_ID=0
unset ROS_LOCALHOST_ONLY
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
```

The Pi host itself does not have ROS installed. A `/opt/ros/jazzy/setup.bash: No such file` message on the host is expected; run ROS commands only inside a ROS container.

## Before the presentation

1. Use a large, flat, open area with people outside the vehicle’s path.
2. Keep a spotter beside the vehicle and the physical VESC cutoff reachable.
3. Confirm the current Victory-stop patch and gesture map are installed. In a sourced ROS shell in `ece148_ros2_NEW`, check:

   ```bash
   ros2 param get /gesture_processor_node gesture_map_json
   ```

   Expected mapping: `victory: STOP`, `closed_fist: OPEN_BANDAID`, `pointing_up: CLOSE_BOTH`, `iloveyou: OPEN_OTHER`.
4. Confirm the steering servo moves left and right using Donkeycar’s manual steering controls. Then, with throttle set to zero, confirm a ROS steering command also moves the front tires. If either check fails, present the stationary camera/compartment demo only; don’t enable autonomous driving.
5. If the Pi or ROS containers were restarted, roll the unpowered car straight about 2 m to establish GPS course before the driving test.

## Start from a clean session

Close old NTRIP and Donkeycar processes with Ctrl+C in their original host terminals to avoid duplicate processes. Open four terminals/SSH sessions.

### Terminal 1 — Pi host: NTRIP client

```bash
cd ~/ntrip-example
./ntrip_client config.json
```

Leave it running. It should connect to the caster and provide its NMEA TCP stream on port 5000. Verify `config.json` uses the receiver’s current serial device.

### Terminal 2 — Pi host: Donkeycar

```bash
cd ~/GPSCAR
python manage.py drive
```

Leave it running. The ROS TCP bridge should report a Donkeycar client connection on port 8765.

### Terminal 3 — Pi host then `ece148_ros2_NEW`: ROS, camera, and GPS

From the Pi host:

```bash
sudo docker stop ece148_ros2_NEW ece148_ros2_servo 2>/dev/null || true
sudo docker start -ai ece148_ros2_NEW
```

Inside the container, set the ROS environment. Rebuild only if source files changed:

```bash
export ROS_DOMAIN_ID=0
unset ROS_LOCALHOST_ONLY
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/jazzy/setup.bash
cd /ws
colcon build --packages-select ece148_control ece148_compartment ece148_navigation --symlink-install
source /ws/install/setup.bash
```

Start each ROS node once. Navigation starts with motion disabled:

```bash
mkdir -p /tmp/ece148-presentation
ros2 run ece148_gps_bridge ntrip_gps_node >/tmp/ece148-presentation/gps.log 2>&1 &
ros2 run ece148_vast_ping vast_ping_node >/tmp/ece148-presentation/ping.log 2>&1 &
ros2 run ece148_navigation gps_course_node >/tmp/ece148-presentation/course.log 2>&1 &
ros2 run ece148_control drive_arbiter_node >/tmp/ece148-presentation/arbiter.log 2>&1 &
python3 /ws/donkeycar_tcp_bridge/ros2_tcp_bridge_node.py >/tmp/ece148-presentation/bridge.log 2>&1 &
ros2 run ece148_navigation ping_navigation_node --ros-args -p allow_motion:=false >/tmp/ece148-presentation/navigation.log 2>&1 &
ros2 run ece148_vision oak_image_node >/tmp/ece148-presentation/camera.log 2>&1 &
ros2 run ece148_vision gesture_inference_node --ros-args -p confidence_threshold:=0.5 >/tmp/ece148-presentation/vision.log 2>&1 &
ros2 run ece148_compartment gesture_processor_node --ros-args -p min_confidence:=0.5 >/tmp/ece148-presentation/gestures.log 2>&1 &
sleep 5
ros2 node list
```

Expected in this container: `/ntrip_gps_node`, `/vast_ping_node`, `/gps_course_node`, `/drive_arbiter_node`, `/donkeycar_tcp_bridge`, `/ping_navigation_node`, `/oak_image_node`, `/gesture_inference_node`, `/gesture_processor_node`. Do not start `approach_controller_node` for this presentation behavior; Victory means stop.

### Terminal 4 — second Pi SSH session then `ece148_ros2_servo`: Mega

From another Windows PowerShell window, SSH to the Pi and start the servo container:

```powershell
ssh pi@ucsdrobocar-148-02.local
```

```bash
sudo docker start -ai ece148_ros2_servo
```

Inside the container:

```bash
export ROS_DOMAIN_ID=0
unset ROS_LOCALHOST_ONLY
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
ros2 run ece148_compartment mega_servo_node --ros-args \
  -p serial_port:=/dev/ttyACM0 \
  -p baud_rate:=115200 \
  -p servo1_open_angle:=60 \
  -p servo1_closed_angle:=150
```

Those Servo 1 angle overrides preserve the Bandaid servo direction last requested. Node launch parameters reset when the container/node restarts.

## Verify the stack while stationary

Open another Pi SSH session and enter `ece148_ros2_NEW`:

```bash
sudo docker exec -it ece148_ros2_NEW bash
export ROS_DOMAIN_ID=0
unset ROS_LOCALHOST_ONLY
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
```

Check GPS and heading:

```bash
ros2 topic echo /gps/fix --once
ros2 topic echo /gps/heading --once
```

Check camera labels and confidence:

```bash
ros2 topic echo /gesture/detections
```

Check compartment commands in a second sourced shell:

```bash
ros2 topic echo /compartment/command
```

With drive power disabled, confirm Victory is recognized and the processor reports the stop latch. For the drive output, a latched Victory stop should produce `enabled: true`, `throttle: 0.0`, `mode: person_approach` on `/donkeycar/drive_command`.

## Supervised GPS driving test

Keep `forward_throttle` at the previously working low setting (`-0.05`) until the steering checks pass. Do not jump to `-0.2` to fix steering. The ping accuracy must be interpreted as coarse; do not test a target only a few meters away if phone accuracy is much larger.

1. With the car stopped and VESC cutoff available, ensure navigation motion is off:

   ```bash
   ros2 param set /ping_navigation_node allow_motion false
   ```

2. If Victory was previously detected, clear the stop latch with navigation still disabled:

   ```bash
   ros2 topic pub --once /approach/reset std_msgs/msg/Bool "{data: true}"
   ```

3. Send one fresh ping. It expires after about 120 seconds, so send it after setup.
4. Verify `/gps/heading` is available and `/navigation/status` reports a valid target. If course was lost on restart, roll the unpowered car straight about 2 m and check heading again.
5. For a steering-only check, set throttle to zero, send a fresh ping visibly to one side, and enable the navigation node briefly:

   ```bash
   ros2 param set /ping_navigation_node forward_throttle 0.0
   ros2 param set /ping_navigation_node allow_motion true
   ros2 topic echo /navigation/status
   ```

   Let the status print, then press Ctrl+C to stop only that display. It should report a nonzero bearing error. In another sourced terminal, inspect the drive topics:

   ```bash
   ros2 topic echo /navigation/drive_command
   ros2 topic echo /donkeycar/drive_command
   ```

   These should show nonzero steering and zero throttle. Verify the physical front tires turn in that direction. Recent logs showed nonzero steering leaving navigation and the arbiter, but the front tires were reported not to adjust; fix Donkeycar steering actuator integration before proceeding if that remains true.

6. Once steering direction is verified, restore the known low throttle and prepare for a brief low-speed run:

   ```bash
   ros2 param set /ping_navigation_node allow_motion false
   ros2 param set /ping_navigation_node forward_throttle -0.05
   ```

7. Stage the vehicle in the clear, send a fresh ping, start a live `/donkeycar/drive_command` echo, and enable motion:

   ```bash
   ros2 param set /ping_navigation_node allow_motion true
   ```

8. Present a stable Victory sign. Confirm the arbiter outputs zero throttle and latches the stop. If it does not stop immediately, use the physical VESC cutoff.
9. When the test is complete, disable navigation:

   ```bash
   ros2 param set /ping_navigation_node allow_motion false
   ```

## Restarting after a Victory stop

A new ping does **not** clear the stop latch. With navigation disabled, reset explicitly, send a fresh ping, and re-enable only after the car is staged:

```bash
ros2 param set /ping_navigation_node allow_motion false
ros2 topic pub --once /approach/reset std_msgs/msg/Bool "{data: true}"
```

Send a new ping, then:

```bash
ros2 param set /ping_navigation_node allow_motion true
```

## Shutdown

Use the physical cutoff first if the car is moving. Disable navigation, then stop each host process with Ctrl+C in its terminal. Stop the containers from the Pi host if needed:

```bash
sudo docker stop ece148_ros2_NEW ece148_ros2_servo
```

Do not use Ctrl+C in a `docker start -ai` shell as a normal way to leave it while the system is running; it stops the attached container.

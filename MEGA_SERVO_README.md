# Mega 2560 servo and drive indicator firmware

This sketch is designed for the reported Arduino Mega 2560 wiring:

- Servo 1 / Bandaid compartment signal: pin 10
- Servo 2 / other compartment signal: pin 9
- Visual drive indicator LED: pin 42, with a series resistor
- Serial baud: 115200

It uses the serial protocol expected by the current ROS servo node for individual servo commands:

- `1,150` moves only servo 1 and replies `OK:S1=150`
- `2,150` moves only servo 2 and replies `OK:S2=150`
- `D,1` starts the drive indicator and refreshes its heartbeat
- `D,0` turns the drive indicator off

The LED toggles every 300 ms while drive heartbeats arrive. If no `D,1` refresh arrives for 1.5 seconds, the indicator turns off. The Pi-side ROS node still needs to be extended to send `D,1` while the vehicle is commanded to move and `D,0` when stopped; the current servo node does not send these drive-state commands yet.

Servo positions initialize once at boot (90 degrees by default). The main loop does not rewrite servo angles. A servo is written only when its own ID is received. `OPEN_OTHER` must target servo ID 2 in the Pi-side action mapping. `CLOSE_BOTH` intentionally sends one command to each servo.

## Before uploading

1. Confirm that pin 10 is the Bandaid servo signal and pin 9 is the other servo signal. Swap the two constants in the sketch if the wiring is opposite.
2. Check the safe mechanical angle limits for both compartments. The sketch accepts 0–180 degrees; adjust these limits and the default angles to values verified with the linkages disconnected.
3. Use a suitable regulated servo supply, with controller and servo grounds connected as required. Do not power servos from the 16.8 V vehicle battery or directly from the Mega 5 V output.
4. Keep VESC drive power off and remove/clear compartment linkages during initial bench tests. Have the instructor supervise powered tests.

## Upload and verify

Open `mega_servo_siren.ino` in Arduino IDE, select **Arduino Mega or Mega 2560** and the Mega's serial port, then upload. The source file must be copied to the Pi or the computer running Arduino IDE; ROS firmware is not uploaded by `colcon build`.

Test the protocol with the servo linkages disconnected. The existing ROS node should receive the exact acknowledgment `OK:S1=<angle>` or `OK:S2=<angle>` for a single-servo command. The Pi node must be updated before the LED feature can work; do not send drive-state commands from a separate process that opens the same Mega serial port.

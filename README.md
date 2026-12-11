# Team 2 Final Project. Autonomous Emergency Response Vehicle. (UCSD ECE/MAE 148 Fall 2026)

Project where we created an autonmous vehicle that can recieve and respond to GPS pings, navigate to pigned positions, and use a hand recognition model to open specific compartments to dispense medical aid. This project was completed by Team 2: Tyler Blick, Vincent Nguyen, Sage Nguyen, and Aadi Bagga. 

This vehicle operates with ROS 2, an Arduino Mega 2560, raspberry Pi 5, 2 servo motors, the Point One USB-C Smart Antenna, and an OAK-D Light Camera running an American Sign Language image recognition model. 

# Must Haves

1. Navigation: The car will be able to navigate based on GPS ping in open field. (WORKS)
2. Detection: The Camera will be able to detect different gestures. (WORKS)
3. Processing: The car will be able to process the gesture and determine what kind of help is needed. (WORKS)
4. Mechanical Dispense: The car will be able to dispense medical aid based on gesture.

# Nice to Haves

1. LED SIREN LIGHTS: LED at the top to replicate ambulance lights. (Incomplete)
2. Audible Siren: Siren at the top of the car once a GPS ping is detected will stop once reached ping .(Incomplete)
3. Patrol: Patrol the area by spinning in loop until a GPS ping is detected. (WORKS)
4. Live Tracking: Live tracking using a web server to current position and  navigation path. (Incomplete)

# Behavior of Project
1. The car is turned on and awaiting a ping from the pinging website CONNECTED TO SAME NETWORK: https://vincente-nguyen-0.github.io/vast-ping/
2. Ping is sent to the car and the car navigates to the pinged position.
3. Once car arrives to pinged position it actively searches for the "Victory" hand signal to stop the navigation.
4. Once stopped, either put up a "closed fist" or the sign "I love you" to open a compartment.
5. Once you have been aided, show the camera "point up" to have both of the compartments close to reset the mechanical systems.

# IMPORTANT NOTES:
-The GPS navigation DOES WORK as the car does navigate to the region the ping was sent to. HOWEVER, due to the way the navigation algorithm was generated alongside the webserver and GPS module, it only navigates to a general region of where the ping is. 
-As a result, we made it so our car patrols the general region of where the ping is so it can look around for the 'Victory' hand signal.
-The entire car must be connected to a phone hotspot as any of the UCSD WiFi networks block the pinging site from working. 
-In order to refine GPS navigation, an IMU would aid in the car's navigation precision.

# Node workflow
This image reflects the general idea of what ROS2 nodes are active in the Pi and how they interact with eachother.

<img width="714" height="401" alt="image" src="https://github.com/user-attachments/assets/cd6fe32a-01f7-48b5-b13e-7b07b923ca27" />

# Gantt Chart
<img width="931" height="325" alt="image" src="https://github.com/user-attachments/assets/19f730f5-20e2-470c-9b57-6d0ff0496dd5" />

# Software Setup Documentation

This folder contains the project source updates and final setup notes prepared for the submission branch. It is an **overlay for the team's existing repository**, not a complete replacement for the repository: the original checkout was not present in this workspace. Keep the existing package metadata, GPS bridge, ping receiver, and OAK camera package files.

## Files included

- `src/ece148_navigation/...`: GPS course and ping navigation nodes. Motion defaults to disabled. The current tuning defaults are steering sign `+1.0`, steering gain `0.7`, steering limit `0.5`, and forward throttle `-0.1`.
- `src/ece148_compartment/.../gesture_processor_node.py`: Victory stop/approach handling and compartment gesture map.
- `src/ece148_control/.../drive_arbiter_node.py`: latched Victory stop; GPS drive commands remain blocked until an operator reset.
- `donkeycar_tcp_bridge/`: ROS/TCP bridge and Donkeycar override integration.
- `mega_servo_siren.ino`: Arduino Mega servo and siren sketch.
- `FINAL_PRESENTATION_SETUP.md` and `MEGA_SERVO_README.md`: setup and run instructions.

## Add these files to a GitHub branch

1. In GitHub Desktop, select the project repository and create a new branch, for example `final-project-submission`.
2. Open the local repository folder using **Repository → Show in Explorer**.
3. Copy the contents of this folder into the repository root, allowing the included `src` and `donkeycar_tcp_bridge` files to merge with the existing folders. Keep the existing package files and other project source files.
4. Review the changed files in GitHub Desktop. Commit with a message such as `Prepare final ROS 2 project submission`, then publish/push the branch.

Do not upload trained model weights, API keys, NTRIP credentials, build/install/log folders, or machine-specific secrets.

## Build the changed ROS packages on the Pi

After switching the Pi checkout to the new branch, build inside the ROS container:

```bash
cd /ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select ece148_navigation ece148_compartment ece148_control --symlink-install
source /ws/install/setup.bash
```

The navigation node's safe default is `allow_motion:=false`. For a supervised test, verify the ping accuracy, fresh GPS fix/course, Donkeycar connection, and drive output before enabling motion. GPS course comes from movement and can lag; phone pings with accuracy comparable to or larger than the car-to-goal distance cannot provide a dependable direction.

## Current gesture actions

- Stable Victory: latch a zero-throttle stop and mark approach ready.
- Closed Fist: open the Bandaid compartment.
- I Love You: open the other compartment.
- Pointing Up: close both compartments.

The stop is intentionally latched. Clear it with `/approach/reset` only after disabling navigation and confirming the vehicle is safe:

```bash
ros2 param set /ping_navigation_node allow_motion false
ros2 topic pub --once /approach/reset std_msgs/msg/Bool "{data: true}"
```

## Verification status

These source files were assembled from the project's available patches. They were not built or hardware-tested in this Windows workspace. The team has reported that manual Donkeycar steering and rear-wheel drive work, but GPS navigation has still shown circling and unreliable approach behavior. Treat the steering tuning values as the latest intended settings, not as proof of reliable waypoint navigation. Keep the physical cutoff accessible during any motion test.

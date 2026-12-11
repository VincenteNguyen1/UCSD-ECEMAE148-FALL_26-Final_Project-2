# Team 2 Final Project. Autonomous Emergency Response Vehicle. (UCSD ECE/MAE 148 Fall 2026)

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

# SB Robotics Control

Shared ROS 2 hardware and driver nodes for SB Robotics robots.

## Executables

- **hardware_interface**: Sends wheel commands and reads wheel feedback as CAN frames
- **extended_joy**: Joystick extension buttons (lights, horn) on top of teleop
- **ydlidar_g4_node**: YDLIDAR driver, built only when the YDLIDAR SDK is found

> Note: Device drivers are moving to [sbrobotics_drivers](https://github.com/SupersonicBeeRobotics/sbrobotics_drivers); the Kinect node is already there. The audio, GPS and IMU sources are not built yet. Robot-specific launch files and parameters live in the robot repositories, for example `comb_bringup`.

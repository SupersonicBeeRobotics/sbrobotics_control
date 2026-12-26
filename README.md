# SB Robotics Control

CAN interface between ROS 2 and the SB Robotics IO board.

## Executables

- **hardware_interface**: Sends wheel commands and reads wheel feedback as CAN frames

> Note: This node belongs to the original setup, where an ESP32 passed the frames on to CAN. It is not connected to the drive controller. A ros2_control driver that talks to the [IO board](https://github.com/SupersonicBeeRobotics/sbrobotics_io_board) directly will replace it.

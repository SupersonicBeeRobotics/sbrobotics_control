# SB Robotics control

This ROS 2 package builds the standalone hardware interface node, CAN frame wrapper, extended joystick and Kinect USB auxiliary node. The YDLIDAR executable requires a discoverable SDK. Comb-specific launch, parameters, media and host rules are installed by comb_bringup in comb_robot. The physical node is not yet a ros2_control SystemInterface. Audio, legacy rosserial and sensor launch paths require further porting.

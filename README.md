# SB Robotics Control

`ros2_control` plugin for the [SB Robotics IO board](https://github.com/SupersonicBeeRobotics/sbrobotics_io_board): four wheels, horn and lights over CANopen.

## Usage

```xml
<ros2_control name="drive" type="system">
  <hardware>
    <plugin>sbrobotics_control/IoBoardSystem</plugin>
    <param name="can_interface">can0</param>
  </hardware>
  <joint name="front_left_wheel">
    <param name="motor">1</param>
    <command_interface name="velocity"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  <!-- and motors 2 to 4 -->
</ros2_control>
```

Optional parameters: `node_id` (10) and `edges_per_turn` (90). The controller manager must run at 20 Hz or faster.

## Topics

- **/horn** (`std_msgs/Bool`): Must be repeated, the horn stops after 0.5 s without messages
- **/lights** (`std_msgs/Bool`): Stay as they are until the next message

## Behaviour

- It waits for the board and connects again when the board comes back.
- The motors are only enabled while all commanded speeds are zero. After a fault or a lost connection, release the stick first.
- It refuses a board with other CAN messages than it knows.

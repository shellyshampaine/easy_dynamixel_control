# servo_bridge

ROS 2 bridge between the Arduino UNO R4 + DYNAMIXEL Shield firmware
([`arduino/two_servos`](../arduino/two_servos)) and ROS 2 topics.
Up to three servos: arm joint 1 (ID 1), arm joint 2 (ID 2), gripper (ID 3).

| Topic | Type | Direction |
|---|---|---|
| `arm/joint_states` | `sensor_msgs/JointState` | published, ~20 Hz, connected joints only, position [rad] / velocity [rad/s] |
| `arm/setpoint_reached` | `servo_bridge/SetpointReached` | published, ~20 Hz, `joint1` / `joint2` / `gripper` bools (false if not connected) |
| `arm/raw_position` | `std_msgs/Int32MultiArray` | published, ~20 Hz, always 3 ints `[joint1, joint2, gripper]`: raw encoder ticks straight from the motors (0..4095), `-1` if not connected / no reply |
| `arm/goal` | `sensor_msgs/JointState` | subscribed, goal position [rad] for **every connected** joint |

### Connected servos

The board pings IDs 1-3 **once at startup** and keeps the ones that answer. It reports them in a
`C <n> <ids...>` line, which the bridge also requests on every (re)connect. Log example:

```
[servo_bridge]: 2 of 3 servos connected: arm_joint1 (ID 1), arm_joint2 (ID 2)
```

To add a servo later, plug it in and **reset the board** (reset button, or replug USB).

### Goals

A goal must contain exactly one position per **connected** joint: either with the names of all
connected joints (any order) or with no names (then in `servo_ids` order, skipping joints that
are not connected). Goals with the wrong number of positions, unknown, unconnected or repeated
names, NaN/inf values, or a position outside the joint limits are ignored as a whole and logged as
a warning; no servo moves.

### Joint frame and limits

Fixed in the code (`kJoints` in `src/servo_bridge_node.cpp`), not configurable at runtime.
`arm/joint_states` and `arm/goal` both use this frame:
`value = direction × (tick − zero_tick) × units_per_tick`.

| Joint | Unit | Value 0 at tick | Direction | Limits | Tick range |
|---|---|---|---|---|---|
| joint1 (`arm_joint1`) | rad | 3065 (π/2 = 2041, upright) | −1 | 0 … π | 1017 … 3065 |
| joint2 (`arm_joint2`) | rad | 1835 | +1 | −π/2 … +π/2 | 811 … 2859 |
| gripper | opening, 0 … 1 | 1800 = 0 (closed) | −1 | 0 … 1 | 1200 (open) … 1800 (closed) |

The gripper value is linear in ticks: `opening = (1800 − tick) / 600`, so 0.5 = tick 1500.
Its velocity on `arm/joint_states` is in opening units per second.

`arm/raw_position` is not affected: it always carries the motors' raw ticks.
Other parameters are in [`config/servo_bridge.yaml`](config/servo_bridge.yaml).

## Build (inside the container)

```bash
cd $ROS_WS
colcon build --packages-select servo_bridge
source install/setup.bash
```

## Run

```bash
ros2 launch servo_bridge servo_bridge.launch.py port:=/dev/ttyACM0
```

## Try it

```bash
ros2 topic echo /arm/joint_states
ros2 topic echo /arm/setpoint_reached

# With 3 servos connected: all three by name (any order) ...
ros2 topic pub --once /arm/goal sensor_msgs/msg/JointState \
  "{name: [arm_joint1, arm_joint2, gripper], position: [0.5, 0.0, -0.3]}"
# ... or in order (joint1, joint2, gripper), no names
ros2 topic pub --once /arm/goal sensor_msgs/msg/JointState "{position: [0.0, 0.0, 0.0]}"

# With only the two arm servos connected:
ros2 topic pub --once /arm/goal sensor_msgs/msg/JointState "{position: [0.5, -0.5]}"
# ... while this one is ignored (gripper not connected):
ros2 topic pub --once /arm/goal sensor_msgs/msg/JointState "{position: [0.5, -0.5, 0.0]}"
```

## Testing the firmware without ROS

Use the PlatformIO serial monitor on Windows (the stream scrolls; type `G 1 2048` + Enter).
Only one program can hold the port, so stop the bridge first.

`talker` (also built here) is the older request/reply terminal. It prints replies until the board
goes quiet, which never happens with the streaming firmware, so it only suits request/reply sketches.

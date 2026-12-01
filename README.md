# teleop_twist_keyboard
Generic Keyboard Teleoperation for ROS

## Run

```sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Publishing to a different topic (in this case `my_cmd_vel`).
```sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=my_cmd_vel
```

## Usage

```
左手 W/S 升降，A/D 左右转向
右手 I/K 前后，J/L 左右平移
1 解锁，2 上锁，3 请求 OFFBOARD
Q/Z 提高或降低线速度上限 10%，E/C 提高或降低偏航角速度上限 10%
停止收到某轴的重复按键后，该轴自动回中
Ctrl+C 退出
```

## Parameters
- `stamped (bool, default: false)`
  - If false (the default), publish a `geometry_msgs/msg/Twist` message.  If true, publish a `geometry_msgs/msg/TwistStamped` message.
- `frame_id (string, default: '')`
  - When `stamped` is true, the frame_id to use when publishing the `geometry_msgs/msg/TwistStamped` message.
- `speed (double, default: 0.5)`
  - The speed the node starts with by default.
- `turn (double, default: 1.0)`
  - The turn rate (rad/s) the node starts with by default.
# Copyright 2011 Brown University Robotics.
# Copyright 2017 Open Source Robotics Foundation, Inc.
# All rights reserved.
#
# Software License Agreement (BSD License 2.0)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of the Willow Garage nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import os
import select
import sys
import time

import geometry_msgs.msg
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
import rcl_interfaces.msg
import rclpy
from rclpy.qos import qos_profile_sensor_data

if sys.platform == 'win32':
    import msvcrt
else:
    import termios
    import tty

msg = """
无人机键盘控制
左手 W/S 升降，A/D 左右转向
右手 I/K 前后，J/L 左右平移
1 解锁，2 上锁，3 请求 OFFBOARD
Q/Z 调线速度，E/C 调转向速度
Ctrl+C 退出
停止收到某轴的重复按键后，该轴自动回中
"""

moveBindings = {
    'i': (1, 0, 0, 0),
    'k': (-1, 0, 0, 0),
    'j': (0, 1, 0, 0),
    'l': (0, -1, 0, 0),
    'w': (0, 0, 1, 0),
    's': (0, 0, -1, 0),
    'a': (0, 0, 0, 1),
    'd': (0, 0, 0, -1),
}

speedBindings = {
    'q': (1.1, 1),
    'z': (.9, 1),
    'e': (1, 1.1),
    'c': (1, .9),
}

# 短暂等待并读取一个按键
def getKey():
    if sys.platform == 'win32':
        if not msvcrt.kbhit():
            time.sleep(0.01)
            return ''
        key = msvcrt.getwch()
        if key in ('\x00', '\xe0'):
            msvcrt.getwch()
            return ''
        return key

    if select.select([sys.stdin], [], [], 0.01)[0]:
        key = os.read(sys.stdin.fileno(), 1)
        return key.decode('ascii', errors='ignore') if key else '\x03'
    return ''

# 保存终端原有设置以便退出时恢复
def saveTerminalSettings():
    if sys.platform == 'win32':
        return None
    return termios.tcgetattr(sys.stdin)

# 恢复终端原有设置
def restoreTerminalSettings(old_settings):
    if sys.platform == 'win32':
        return
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

# 格式化线速度和偏航角速度上限
def vels(speed, turn):
    return 'currently:\tspeed %.2f\tturn %.2f ' % (speed, turn)

# 读取键盘输入并发布手控指令
def main():
    if not sys.stdin.isatty():
        print('键盘控制需要交互终端', file=sys.stderr)
        return 1
    settings = saveTerminalSettings()

    rclpy.init()

    node = rclpy.create_node('teleop_twist_keyboard')

    # parameters
    read_only_descriptor = rcl_interfaces.msg.ParameterDescriptor(read_only=True)
    stamped = node.declare_parameter('stamped', False, read_only_descriptor).value
    frame_id = node.declare_parameter('frame_id', '', read_only_descriptor).value
    speed = node.declare_parameter('speed', 0.5, read_only_descriptor).value
    turn = node.declare_parameter('turn', 1.0, read_only_descriptor).value

    if not stamped and frame_id:
        raise Exception("'frame_id' can only be set when 'stamped' is True")

    if stamped:
        TwistMsg = geometry_msgs.msg.TwistStamped
    else:
        TwistMsg = geometry_msgs.msg.Twist

    pub = node.create_publisher(TwistMsg, 'cmd_vel', 10)

    arm_client = node.create_client(CommandBool, 'mavros/cmd/arming')
    mode_client = node.create_client(SetMode, 'mavros/set_mode')
    control_keys = {
        '1': (arm_client, CommandBool.Request(value=True), 'success', '解锁'),
        '2': (arm_client, CommandBool.Request(value=False), 'success', '上锁'),
        '3': (mode_client, SetMode.Request(custom_mode='OFFBOARD'), 'mode_sent', 'OFFBOARD'),
    }

    key_timeout = 0.6
    publish_period = 0.05
    steps = (publish_period,) * 3 + (2.0 * publish_period,)
    directions = [0] * 4
    expires_at = [0.0] * 4
    velocity = [0.0] * 4
    flight_state = None
    last_control_key = {}
    pending = {}

    # 连接、解锁或飞行模式变化时输出状态
    def on_state(message):
        nonlocal flight_state
        state = (message.connected, message.armed, message.mode)
        if state != flight_state:
            flight_state = state
            node.get_logger().info(f'连接={message.connected} 解锁={message.armed} 模式={message.mode}')

    # 忽略连续重复按键并异步发送飞控请求
    def send_control(key, now):
        previous_key = last_control_key.get(key, float('-inf'))
        last_control_key[key] = now
        if now - previous_key < key_timeout:
            return

        client, request, result_field, action = control_keys[key]
        if client in pending and not pending[client].done():
            return
        if not client.service_is_ready():
            node.get_logger().warning(f'{action}服务尚未就绪')
            return

        # 输出飞控服务的响应结果
        def report_result(future):
            response = future.result()
            result = '请求已响应' if getattr(response, result_field) else '请求未通过'
            node.get_logger().info(getattr(response, 'message', '') or f'{action} {result}')

        pending[client] = client.call_async(request)
        pending[client].add_done_callback(report_result)

    node.create_subscription(State, 'mavros/state', on_state, qos_profile_sensor_data)

    twist_msg = TwistMsg()

    if stamped:
        twist = twist_msg.twist
        twist_msg.header.stamp = node.get_clock().now().to_msg()
        twist_msg.header.frame_id = frame_id
    else:
        twist = twist_msg

    next_publish = time.monotonic()
    escape = ''
    escape_deadline = 0.0
    try:
        print(msg)
        print(vels(speed, turn), flush=True)
        if settings is not None:
            tty.setraw(sys.stdin.fileno())

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            key = getKey()
            if key == '\x03':
                break

            now = time.monotonic()
            # 丢弃方向键等终端序列，避免把末尾的 A/D 当成平移键
            if escape == '\x1b' and now >= escape_deadline:
                escape = ''
            if key == '\x1b':
                escape = key
                escape_deadline = now + 0.1
                key = ''
            elif key and escape:
                if escape == '\x1b' and key in '[O':
                    escape = key
                elif escape == '[' and key == '[':
                    escape = '[['
                elif escape == '\x1b' or '@' <= key <= '~':
                    escape = ''
                key = ''

            key = key.lower()
            if key in moveBindings:
                for axis, direction in enumerate(moveBindings[key]):
                    if direction:
                        directions[axis] = direction
                        expires_at[axis] = now + key_timeout
            elif key in speedBindings:
                speed = speed * speedBindings[key][0]
                turn = turn * speedBindings[key][1]
                print(vels(speed, turn), flush=True)
            elif key in control_keys:
                if key == '2':
                    directions[:] = [0] * 4
                send_control(key, now)

            if now < next_publish:
                continue
            next_publish = max(next_publish + publish_period, now + publish_period / 2)
            for axis, limit in enumerate((speed, speed, speed, turn)):
                if now >= expires_at[axis]:
                    directions[axis] = 0
                difference = directions[axis] * limit - velocity[axis]
                step = steps[axis]
                velocity[axis] += max(-step, min(step, difference))
            x, y, z, th = velocity

            if stamped:
                twist_msg.header.stamp = node.get_clock().now().to_msg()

            twist.linear.x = x
            twist.linear.y = y
            twist.linear.z = z
            twist.angular.x = 0.0
            twist.angular.y = 0.0
            twist.angular.z = th
            pub.publish(twist_msg)

    except KeyboardInterrupt:
        pass

    finally:
        restoreTerminalSettings(settings)
        if rclpy.ok():
            if stamped:
                twist_msg.header.stamp = node.get_clock().now().to_msg()

            twist.linear.x = 0.0
            twist.linear.y = 0.0
            twist.linear.z = 0.0
            twist.angular.x = 0.0
            twist.angular.y = 0.0
            twist.angular.z = 0.0
            pub.publish(twist_msg)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0

if __name__ == '__main__':
    sys.exit(main())

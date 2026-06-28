#!/usr/bin/env python3
# Copyright 2023 Georg Novotny
#
# Licensed under the GNU GENERAL PUBLIC LICENSE, Version 3.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.gnu.org/licenses/gpl-3.0.en.html
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import rclpy
from geometry_msgs.msg import Twist, Vector3
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Empty


class TeleopNode(Node):
    def __init__(self) -> None:
        super().__init__('teleop_node')

        # Declare and get parameters
        self.declare_parameter('deadzone', 0.1)
        self.declare_parameter('input_mode', 'xinput')  # 'xinput' for Xbox or 'dinput' for Logitech
        
        self.deadzone = self.get_parameter('deadzone').value
        self.input_mode = self.get_parameter('input_mode').value.lower()
        
        self.get_logger().info(f'Joystick deadzone set to: {self.deadzone}')
        self.get_logger().info(f'Input mode: {self.input_mode} (use "xinput" for Xbox, "dinput" for Logitech)')

        # Subscribers
        self.create_subscription(Joy, 'joy', self.joy_callback, 0)

        # Publishers
        self.cmd_vel_publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        self.takeoff_publisher = self.create_publisher(Empty, 'takeoff', 10)
        self.land_publisher = self.create_publisher(Empty, 'land', 10)

    def apply_deadzone(self, value: float) -> float:
        """
        Apply deadzone to joystick axis value.
        Values within the deadzone are set to 0.0
        """
        if abs(value) < self.deadzone:
            return 0.0
        return value

    def joy_callback(self, msg: Joy) -> None:
        """
        Callback for joystick input

        BUTTONS
        -------
        0 	A (CROSS)
        1 	B (CIRCLE)
        2 	X (SQUARE)
        3 	Y (TRIANGLE)
        4 	BACK (SELECT)
        5 	GUIDE (Middle/Manufacturer Button)
        6 	START
        7 	LEFTSTICK
        8 	RIGHTSTICK
        9 	LEFTSHOULDER
        10 	RIGHTSHOULDER
        11 	DPAD_UP
        12 	DPAD_DOWN
        13 	DPAD_LEFT
        14 	DPAD_RIGHT
        15 	MISC1 (Depends on the controller manufacturer, but is usually at a similar location on the controller as back/start)
        16 	PADDLE1 (Upper left, facing the back of the controller if present)
        17 	PADDLE2 (Upper right, facing the back of the controller if present)
        18 	PADDLE3 (Lower left, facing the back of the controller if present)
        19 	PADDLE4 (Lower right, facing the back of the controller if present)
        20 	TOUCHPAD (If present. Button status only)

        AXES (varies by controller mode)
        ------------------------------
        XInput (Xbox controllers):
        0 	Left Stick X (angular yaw)
        1 	Left Stick Y (vertical up/down)
        2 	Left Trigger (LT)
        3 	Right Stick X (strafe left/right)
        4 	Right Stick Y (forward/back)
        5 	Right Trigger (RT)
        
        DirectInput (Logitech/older controllers):
        0 	Left Stick X (angular yaw)
        1 	Left Stick Y (vertical up/down)
        2 	Right Stick X (strafe left/right)
        3 	Right Stick Y (forward/back)
        4-5	Various (triggers/other)
        """
        # Apply deadzone to all axes to prevent drift
        linear_vec = Vector3()
        angular_vec = Vector3()

        min_axes = 5 if self.input_mode == 'xinput' else 4
        if len(msg.axes) < min_axes:
            return  # non-gamepad HID device (e.g. keyboard system control), skip

        if self.input_mode == 'xinput':
            # Xbox controller mapping (XInput)
            linear_vec.x = self.apply_deadzone(msg.axes[4])   # Right Stick Y - forward/back
            linear_vec.y = self.apply_deadzone(msg.axes[3])   # Right Stick X - left/right strafe
            linear_vec.z = self.apply_deadzone(msg.axes[1])   # Left Stick Y - up/down
            angular_vec.z = self.apply_deadzone(msg.axes[0])  # Left Stick X - yaw rotation
        else:
            # DirectInput (Logitech) mapping
            linear_vec.x = self.apply_deadzone(msg.axes[3])   # Right Stick Y - forward/back
            linear_vec.y = self.apply_deadzone(msg.axes[2])   # Right Stick X - left/right strafe
            linear_vec.z = self.apply_deadzone(msg.axes[1])   # Left Stick Y - up/down
            angular_vec.z = self.apply_deadzone(msg.axes[0])  # Left Stick X - yaw rotation

        self.cmd_vel_publisher.publish(Twist(linear=linear_vec, angular=angular_vec))

        # Handle other keys for different movements
        if msg.buttons[0] == 1:
            # Takeoff
            self.takeoff_publisher.publish(Empty())
        elif msg.buttons[1] == 1:
            # Land
            self.cmd_vel_publisher.publish(Twist())
            self.land_publisher.publish(Empty())


def main(args=None):
    rclpy.init(args=args)

    try:
        teleop_node = TeleopNode()
        rclpy.spin(teleop_node)

    finally:
        teleop_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

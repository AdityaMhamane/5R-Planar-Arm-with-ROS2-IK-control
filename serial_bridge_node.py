#!/usr/bin/env python3
"""
ROS 2 to Arduino Serial Bridge Node for 5R Planar Stepper Motors.
Relays /stepper_commands [stepA, stepB] to Arduino Nano via Serial at 115200 baud.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray

try:
    import serial
except ImportError:
    serial = None


class StepperSerialBridge(Node):
    def __init__(self):
        super().__init__('stepper_serial_bridge')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)

        self.port = self.get_parameter('port').value
        self.baud = self.get_parameter('baudrate').value
        self.ser = None

        if serial is not None:
            try:
                self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
                self.get_logger().info(f"Connected to Arduino on {self.port} at {self.baud} baud.")
            except Exception as e:
                self.get_logger().warn(f"Could not open serial port {self.port}: {e}. Running in dry-run mode.")
        else:
            self.get_logger().warn("pyserial is not installed. Install via: pip install pyserial")

        self.sub = self.create_subscription(
            Int32MultiArray,
            '/stepper_commands',
            self.cmd_callback,
            10
        )

    def cmd_callback(self, msg: Int32MultiArray):
        if len(msg.data) >= 2:
            stepA, stepB = msg.data[0], msg.data[1]
            cmd_str = f"A:{stepA},B:{stepB}\n"
            if self.ser and self.ser.is_open:
                self.ser.write(cmd_str.encode('utf-8'))
                self.get_logger().info(f"Sent to Arduino: {cmd_str.strip()}")
            else:
                self.get_logger().info(f"[Dry Run] Serial command: {cmd_str.strip()}")


def main(args=None):
    rclpy.init(args=args)
    node = StepperSerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

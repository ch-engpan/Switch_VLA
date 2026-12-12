# command_node.py

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
import dynamixel_sdk as dxl
import argparse
import sys

# Control table address for XL330-M077
ADDR_XL330_TORQUE_ENABLE = 64  # Address for enabling/disabling torque

# Protocol version
PROTOCOL_VERSION = 2.0  # XL330 uses protocol version 2.0

TORQUE_ENABLE = 1
TORQUE_DISABLE = 0

class CommandNode(Node):
    def __init__(self, node_name, device_name, baud_rate):
        super().__init__(node_name)

        self.device_name = device_name
        self.baud_rate = baud_rate

        # Initialize the SDK and motor
        self.port_handler = dxl.PortHandler(self.device_name)
        self.packet_handler = dxl.PacketHandler(PROTOCOL_VERSION)

        # Open port
        if not self.port_handler.openPort():
            self.get_logger().error(f'Failed to open the port: {self.device_name}')
        else:
            self.get_logger().info(f'Successfully opened the port: {self.device_name}')

        # Set baud rate
        if not self.port_handler.setBaudRate(self.baud_rate):
            self.get_logger().error(f'Failed to set baud rate: {self.baud_rate}')
        else:
            self.get_logger().info(f'Successfully set baud rate: {self.baud_rate}')

        # Subscribe to the command topic
        self.subscription = self.create_subscription(
            Int32MultiArray,
            f'{node_name}/command',
            self.command_callback,
            10
        )
        self.subscription  # prevent unused variable warning

    def command_callback(self, msg):
        motor_id = msg.data[0]
        action = msg.data[1]

        if action == 1:
            result, error = self.packet_handler.write1ByteTxRx(self.port_handler, motor_id, ADDR_XL330_TORQUE_ENABLE, TORQUE_ENABLE)
            if result != dxl.COMM_SUCCESS:
                self.get_logger().error(f'Failed to enable torque for motor {motor_id}: {self.packet_handler.getTxRxResult(result)}')
            elif error != 0:
                self.get_logger().error(f'Error enabling torque for motor {motor_id}: {self.packet_handler.getRxPacketError(error)}')
            else:
                self.get_logger().info(f'Enabled torque for motor {motor_id}')
        elif action == 0:
            result, error = self.packet_handler.write1ByteTxRx(self.port_handler, motor_id, ADDR_XL330_TORQUE_ENABLE, TORQUE_DISABLE)
            if result != dxl.COMM_SUCCESS:
                self.get_logger().error(f'Failed to disable torque for motor {motor_id}: {self.packet_handler.getTxRxResult(result)}')
            elif error != 0:
                self.get_logger().error(f'Error disabling torque for motor {motor_id}: {self.packet_handler.getRxPacketError(error)}')
            else:
                self.get_logger().info(f'Disabled torque for motor {motor_id}')
        else:
            self.get_logger().error(f'Invalid command: {action}')

def main():
    rclpy.init(args=sys.argv)

    # Parse arguments to get parameters
    parser = argparse.ArgumentParser()
    parser.add_argument('--node_name', type=str, required=True, help='Name of the ROS 2 node')
    parser.add_argument('--device_name', type=str, required=True, help='COM port of the device')
    parser.add_argument('--baud_rate', type=int, required=True, help='Baud rate for the device')
    parsed_args, unknown = parser.parse_known_args(args=sys.argv[1:])

    command_node = CommandNode(parsed_args.node_name, parsed_args.device_name, parsed_args.baud_rate)
    rclpy.spin(command_node)
    
    command_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

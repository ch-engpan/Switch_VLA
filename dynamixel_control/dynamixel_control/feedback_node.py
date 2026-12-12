# combined_node.py

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Int32MultiArray
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead, COMM_SUCCESS
from rclpy.qos import qos_profile_services_default
from rclpy.callback_groups import ReentrantCallbackGroup
from example_interfaces.srv import Trigger
import argparse
import sys

# Control table address for XL330-M077
ADDR_XL330_TORQUE_ENABLE = 64
ADDR_XL330_PRESENT_POSITION = 132
LEN_XL330_PRESENT_POSITION = 4

# Protocol version
PROTOCOL_VERSION = 2.0

TORQUE_ENABLE = 1
TORQUE_DISABLE = 0

class CombinedNode(Node):
    def __init__(self, node_name, device_name, baud_rate):
        super().__init__(node_name)

        self.device_name = device_name
        self.baud_rate = baud_rate

        # Create publisher for feedback
        self.feedback_publisher = self.create_publisher(Float64MultiArray, f'{node_name}/dynamixel_positions', 10)
        
        # Set timer period (in seconds) for publishing feedback
        self.timer_period = 0.1
        self.timer = self.create_timer(self.timer_period, self.feedback_callback)

        # Initialize the SDK and motor
        self.port_handler = PortHandler(self.device_name)
        self.packet_handler = PacketHandler(PROTOCOL_VERSION)
        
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

        # Initialize GroupSyncRead instance
        self.group_sync_read = GroupSyncRead(self.port_handler, self.packet_handler, ADDR_XL330_PRESENT_POSITION, LEN_XL330_PRESENT_POSITION)

        # Add parameter IDs to GroupSyncRead
        self.available_ids = []
        self.scan_for_ids()

        # Subscribe to the command topic
        self.command_subscription = self.create_subscription(
            Int32MultiArray,
            f'{node_name}/command',
            self.command_callback,
            10
        )
        self.command_subscription  # prevent unused variable warning

        # Add service for scanning IDs
        self.scan_service = self.create_service(
            Trigger,
            f'{node_name}/scan_ids',
            self.handle_scan_ids,
            callback_group=ReentrantCallbackGroup()
        )

    def feedback_callback(self):
        positions = []
        for dxl_id in self.available_ids:
            result, position = self.packet_handler.read4ByteTxRx(self.port_handler, dxl_id, ADDR_XL330_PRESENT_POSITION)
            if result != COMM_SUCCESS:
                self.get_logger().error(f'Read position failed for ID {dxl_id}: {self.packet_handler.getTxRxResult(result)}')
                continue
            if position >= 0x80000000:
                position -= 0x100000000
            positions.append(float(position))
        
        msg = Float64MultiArray()
        msg.data = positions
        self.feedback_publisher.publish(msg)
        self.get_logger().info(f'Publishing positions: {msg.data}')

    def command_callback(self, msg):
        motor_id = msg.data[0]
        action = msg.data[1]

        if action == 1:
            result, error = self.packet_handler.write1ByteTxRx(self.port_handler, motor_id, ADDR_XL330_TORQUE_ENABLE, TORQUE_ENABLE)
            if result != COMM_SUCCESS:
                self.get_logger().error(f'Failed to enable torque for motor {motor_id}: {self.packet_handler.getTxRxResult(result)}')
            elif error != 0:
                self.get_logger().error(f'Error enabling torque for motor {motor_id}: {self.packet_handler.getRxPacketError(error)}')
            else:
                self.get_logger().info(f'Enabled torque for motor {motor_id}')
        elif action == 0:
            result, error = self.packet_handler.write1ByteTxRx(self.port_handler, motor_id, ADDR_XL330_TORQUE_ENABLE, TORQUE_DISABLE)
            if result != COMM_SUCCESS:
                self.get_logger().error(f'Failed to disable torque for motor {motor_id}: {self.packet_handler.getTxRxResult(result)}')
            elif error != 0:
                self.get_logger().error(f'Error disabling torque for motor {motor_id}: {self.packet_handler.getRxPacketError(error)}')
            else:
                self.get_logger().info(f'Disabled torque for motor {motor_id}')
        else:
            self.get_logger().error(f'Invalid command: {action}')

    def scan_for_ids(self):
        self.available_ids = []
        for i in range(0, 253):  # Dynamixel ID range from 0 to 252
            result, error = self.packet_handler.ping(self.port_handler, i)
            self.get_logger().info(f'Ping result for ID {i}: {self.packet_handler.getTxRxResult(result)}, error: {self.packet_handler.getRxPacketError(error)}')
            if result == COMM_SUCCESS:
                self.available_ids.append(i)
                self.group_sync_read.addParam(i)
                self.get_logger().info(f'Found Dynamixel ID: {i}')

    def handle_scan_ids(self, request, response):
        self.scan_for_ids()
        response.success = True
        response.message = f'Available IDs: {self.available_ids}'
        self.get_logger().info(response.message)
        return response

def main():
    rclpy.init(args=sys.argv)

    # Parse arguments to get parameters
    parser = argparse.ArgumentParser()
    parser.add_argument('--node_name', type=str, required=True, help='Name of the ROS 2 node')
    parser.add_argument('--device_name', type=str, required=True, help='COM port of the device')
    parser.add_argument('--baud_rate', type=int, required=True, help='Baud rate for the device')
    parsed_args, unknown = parser.parse_known_args(args=sys.argv[1:])

    combined_node = CombinedNode(parsed_args.node_name, parsed_args.device_name, parsed_args.baud_rate)
    rclpy.spin(combined_node)
    
    combined_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

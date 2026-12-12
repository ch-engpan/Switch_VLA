import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead, GroupSyncWrite, COMM_SUCCESS
from rclpy.qos import qos_profile_services_default
from rclpy.callback_groups import ReentrantCallbackGroup
from std_srvs.srv import Trigger
import argparse
import sys
import struct
import json

# Control Frequency
F_Time = 0.001

# Control table address for XL330-M077
ADDR_XL330_TORQUE_ENABLE = 64
ADDR_XL330_OPERATING_MODE = 11
ADDR_XL330_GOAL_POSITION = 116
ADDR_XL330_GOAL_VELOCITY = 104
ADDR_XL330_GOAL_CURRENT = 102
ADDR_XL330_PRESENT_POSITION = 132
LEN_XL330_PRESENT_POSITION = 4
ADDR_XL330_PRESENT_VELOCITY = 128
LEN_XL330_PRESENT_VELOCITY = 4
ADDR_XL330_PRESENT_CURRENT = 126
LEN_XL330_PRESENT_CURRENT = 2

# Profile Velocity Address and Length
ADDR_XL330_PROFILE_VELOCITY = 112  # Replace with the correct address
LEN_XL330_PROFILE_VELOCITY = 4

# Protocol version
PROTOCOL_VERSION = 2.0

TORQUE_ENABLE = 1
TORQUE_DISABLE = 0
POSITION_CONTROL_MODE = 3
VELOCITY_CONTROL_MODE = 1
CURRENT_CONTROL_MODE = 0

# Utility functions for byte and word extraction
def DXL_LOBYTE(w):
    return w & 0xFF

def DXL_HIBYTE(w):
    return (w >> 8) & 0xFF

def DXL_LOWORD(l):
    return l & 0xFFFF

def DXL_HIWORD(l):
    return (l >> 16) & 0xFFFF

class CombinedNode(Node):
    def __init__(self, node_name, device_name, baud_rate):
        super().__init__(node_name)

        self.device_name = device_name
        self.baud_rate = baud_rate

        # Create publisher for feedback
        self.feedback_publisher = self.create_publisher(Float64MultiArray, f'{node_name}/dynamixel_positions', 10)
        
        # Set timer period (in seconds) for publishing feedback
        self.timer_period = F_Time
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

        # Initialize GroupSyncWrite instances
        self.group_sync_write_position = GroupSyncWrite(self.port_handler, self.packet_handler, ADDR_XL330_GOAL_POSITION, LEN_XL330_PRESENT_POSITION)
        self.group_sync_write_velocity = GroupSyncWrite(self.port_handler, self.packet_handler, ADDR_XL330_GOAL_VELOCITY, LEN_XL330_PRESENT_VELOCITY)
        self.group_sync_write_current = GroupSyncWrite(self.port_handler, self.packet_handler, ADDR_XL330_GOAL_CURRENT, LEN_XL330_PRESENT_CURRENT)

        # Add parameter IDs to GroupSyncRead
        self.available_ids = self.search_available_ids()
        for dxl_id in self.available_ids:
            self.group_sync_read.addParam(dxl_id)

        # Subscribe to the command topic
        self.command_subscription = self.create_subscription(
            String,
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

    def search_available_ids(self):
        available_ids = []
        dxl_id_dict, dxl_comm_result = self.packet_handler.broadcastPing(self.port_handler)
        self.get_logger().info(f'broadcastPing result: {dxl_id_dict}')
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to broadcast ping: {self.packet_handler.getTxRxResult(dxl_comm_result)}')
            return available_ids
        
        for dxl_id in dxl_id_dict.keys():
            available_ids.append(dxl_id)
            self.get_logger().info(f'Found Dynamixel ID: {dxl_id}')
        return available_ids

    def feedback_callback(self):
        # Sync read positions
        dxl_comm_result = self.group_sync_read.txRxPacket()
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f'Sync read failed: {self.packet_handler.getTxRxResult(dxl_comm_result)}')
            return

        positions = []
        for dxl_id in self.available_ids:
            position = self.group_sync_read.getData(dxl_id, ADDR_XL330_PRESENT_POSITION, LEN_XL330_PRESENT_POSITION)
            if position is None:
                self.get_logger().error(f'Failed to get position data for ID {dxl_id}')
                continue
            if position >= 0x80000000:
                position -= 0x100000000
            positions.append(float(position))
        
        msg = Float64MultiArray()
        msg.data = positions
        self.feedback_publisher.publish(msg)
        self.get_logger().info(f'Publishing positions: {msg.data}')

    def set_profile_velocity(self, motor_id, velocity):
        # Convert the velocity to the appropriate byte format
        param_profile_velocity = [
            DXL_LOBYTE(DXL_LOWORD(velocity)),
            DXL_HIBYTE(DXL_LOWORD(velocity)),
            DXL_LOBYTE(DXL_HIWORD(velocity)),
            DXL_HIBYTE(DXL_HIWORD(velocity))
        ]
        
        # Write the profile velocity to the motor
        result, error = self.packet_handler.write4ByteTxRx(self.port_handler, motor_id, ADDR_XL330_PROFILE_VELOCITY, velocity)
        
        if result != COMM_SUCCESS:
            self.get_logger().error(f'Failed to set profile velocity for motor {motor_id}: {self.packet_handler.getTxRxResult(result)}')
        elif error != 0:
            self.get_logger().error(f'Error setting profile velocity for motor {motor_id}: {self.packet_handler.getRxPacketError(error)}')
        else:
            self.get_logger().info(f'Successfully set profile velocity for motor {motor_id} to {velocity}')

    def command_callback(self, msg):
        try:
            command = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().error(f'Failed to decode JSON: {str(e)}')
            return

        motor_ids = command['DXL_ID']
        command_type = command['CMD_Type']
        command_values = command['CMD_Value']

        # Ensure motor_ids and command_values are always lists
        if not isinstance(motor_ids, list):
            motor_ids = [motor_ids]
        if not isinstance(command_values, list):
            command_values = [command_values]

        self.get_logger().info(f'Received command: DXL_ID={motor_ids}, CMD_Type={command_type}, CMD_Value={command_values}')

        if command_type == 0:  # Change drive mode
            for motor_id, value in zip(motor_ids, command_values):
                if value in [POSITION_CONTROL_MODE, VELOCITY_CONTROL_MODE, CURRENT_CONTROL_MODE]:
                    # Disable torque before changing mode
                    result, error = self.packet_handler.write1ByteTxRx(self.port_handler, motor_id, ADDR_XL330_TORQUE_ENABLE, TORQUE_DISABLE)
                    if result != COMM_SUCCESS:
                        self.get_logger().error(f'Failed to disable torque for mode change on motor {motor_id}: {self.packet_handler.getTxRxResult(result)}')
                        continue
                    elif error != 0:
                        self.get_logger().error(f'Error disabling torque for mode change on motor {motor_id}: {self.packet_handler.getRxPacketError(error)}')
                        continue
                    self.get_logger().info(f'Torque disabled for motor {motor_id} to change mode.')

                    # Change mode
                    self.get_logger().info(f'Attempting to change mode for motor {motor_id} to {value}.')
                    result, error = self.packet_handler.write1ByteTxRx(self.port_handler, motor_id, ADDR_XL330_OPERATING_MODE, value)
                    self.get_logger().info(f'Command executed. Result: {result}, Error: {error}')
                    if result != COMM_SUCCESS:
                        self.get_logger().error(f'Failed to change drive mode for motor {motor_id}: {self.packet_handler.getTxRxResult(result)}')
                        continue
                    elif error != 0:
                        self.get_logger().error(f'Error changing drive mode for motor {motor_id}: {self.packet_handler.getRxPacketError(error)}')
                        continue
                    self.get_logger().info(f'Changed drive mode for motor {motor_id} to {value}')

                    # Enable torque after changing mode
                    result, error = self.packet_handler.write1ByteTxRx(self.port_handler, motor_id, ADDR_XL330_TORQUE_ENABLE, TORQUE_ENABLE)
                    if result != COMM_SUCCESS:
                        self.get_logger().error(f'Failed to enable torque after mode change for motor {motor_id}: {self.packet_handler.getTxRxResult(result)}')
                    elif error != 0:
                        self.get_logger().error(f'Error enabling torque after mode change for motor {motor_id}: {self.packet_handler.getRxPacketError(error)}')
                    else:
                        self.get_logger().info(f'Enabled torque for motor {motor_id} after mode change')
                else:
                    self.get_logger().error(f'Invalid drive mode: {value}')
        elif command_type == 1:  # Enable torque
            for motor_id in motor_ids:
                result, error = self.packet_handler.write1ByteTxRx(self.port_handler, motor_id, ADDR_XL330_TORQUE_ENABLE, TORQUE_ENABLE)
                if result != COMM_SUCCESS:
                    self.get_logger().error(f'Failed to enable torque for motor {motor_id}: {self.packet_handler.getTxRxResult(result)}')
                elif error != 0:
                    self.get_logger().error(f'Error enabling torque for motor {motor_id}: {self.packet_handler.getRxPacketError(error)}')
                else:
                    self.get_logger().info(f'Enabled torque for motor {motor_id}')
        elif command_type == 2:  # Disable torque
            for motor_id in motor_ids:
                result, error = self.packet_handler.write1ByteTxRx(self.port_handler, motor_id, ADDR_XL330_TORQUE_ENABLE, TORQUE_DISABLE)
                if result != COMM_SUCCESS:
                    self.get_logger().error(f'Failed to disable torque for motor {motor_id}: {self.packet_handler.getTxRxResult(result)}')
                elif error != 0:
                    self.get_logger().error(f'Error disabling torque for motor {motor_id}: {self.packet_handler.getRxPacketError(error)}')
                else:
                    self.get_logger().info(f'Disabled torque for motor {motor_id}')
        elif command_type == 3:  # Set position
            for motor_id, value in zip(motor_ids, command_values):
                param_goal_position = [
                    DXL_LOBYTE(DXL_LOWORD(value)),
                    DXL_HIBYTE(DXL_LOWORD(value)),
                    DXL_LOBYTE(DXL_HIWORD(value)),
                    DXL_HIBYTE(DXL_HIWORD(value))
                ]
                dxl_addparam_result = self.group_sync_write_position.addParam(motor_id, param_goal_position)
                if not dxl_addparam_result:
                    self.get_logger().error(f'Failed to add position parameter for motor {motor_id}')
            dxl_comm_result = self.group_sync_write_position.txPacket()
            if dxl_comm_result != COMM_SUCCESS:
                self.get_logger().error(f'Failed to sync write position for motors: {self.packet_handler.getTxRxResult(dxl_comm_result)}')
            self.group_sync_write_position.clearParam()
        elif command_type == 4:  # Set velocity
            for motor_id, value in zip(motor_ids, command_values):
                param_goal_velocity = struct.pack('<i', value)
                dxl_addparam_result = self.group_sync_write_velocity.addParam(motor_id, param_goal_velocity)
                if not dxl_addparam_result:
                    self.get_logger().error(f'Failed to add velocity parameter for motor {motor_id}')
            dxl_comm_result = self.group_sync_write_velocity.txPacket()
            if dxl_comm_result != COMM_SUCCESS:
                self.get_logger().error(f'Failed to sync write velocity for motors: {self.packet_handler.getTxRxResult(dxl_comm_result)}')
            self.group_sync_write_velocity.clearParam()
        elif command_type == 5:  # Set current
            for motor_id, value in zip(motor_ids, command_values):
                param_goal_current = struct.pack('<h', value)
                dxl_addparam_result = self.group_sync_write_current.addParam(motor_id, param_goal_current)
                if not dxl_addparam_result:
                    self.get_logger().error(f'Failed to add current parameter for motor {motor_id}')
            dxl_comm_result = self.group_sync_write_current.txPacket()
            if dxl_comm_result != COMM_SUCCESS:
                self.get_logger().error(f'Failed to sync write current for motors: {self.packet_handler.getTxRxResult(dxl_comm_result)}')
            self.group_sync_write_current.clearParam()
        elif command_type == 6:  # Set profile velocity
            for motor_id, value in zip(motor_ids, command_values):
                self.set_profile_velocity(motor_id, value)

    def handle_scan_ids(self, request, response):
        self.available_ids = self.search_available_ids()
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
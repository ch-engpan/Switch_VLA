import serial, os, json
import rclpy
from rclpy.node import Node
from threading import Thread
from std_msgs.msg import String
from .utility import get_robot_id

class TactileReadoutNode(Node):

    def __init__(self):
        super().__init__('tactile_readout_node')
        self.get_logger().info('Waiting for tactile mcu to intialize....')

        # Parameters
        self.declare_parameter('has_tactile_sensing', True)
        self.has_tactile_sense = self.get_parameter('has_tactile_sensing').get_parameter_value().bool_value

        if self.has_tactile_sense:
            self.get_logger().info('Tactile sensing enabled')
            self.tactile_mcu = serial.Serial(port="/dev/fsr0", baudrate=1000000)

        self.thread = Thread(target=self.serial_readline)
        self.thread.daemon = True
        self.thread.start()

        # Tactile sensing config
        if self.has_tactile_sense:
            while hasattr(self, "_rawTactile") == False:
                pass
            self.tactile_publisher = self.create_publisher(String, 'sensing/tactile/raw', rclpy.qos.qos_profile_sensor_data)
            self.tactile_loop = self.create_timer(0.01, self.tactile_loop_callback) 

        self.get_logger().info('Starting sensor readout node')

    def serial_readline(self):
        while 1:            
            if self.has_tactile_sense:
                self._rawTactile = self.tactile_mcu.readline().decode('utf-8')[:-2]

    def tactile_loop_callback(self):
        if self.has_tactile_sense:
            msg = String()
            msg.data = self._rawTactile
            self.tactile_publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)

    node = TactileReadoutNode()
    rclpy.spin(node)
    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()

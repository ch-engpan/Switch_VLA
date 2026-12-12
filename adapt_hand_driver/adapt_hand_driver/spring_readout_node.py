import serial, os, json
import rclpy
from rclpy.node import Node
from threading import Thread
from sensor_msgs.msg import JointState
from .utility import get_robot_id

class SpringReadoutNode(Node):

    def __init__(self):
        super().__init__('spring_readout_node')
        self.get_logger().info('Waiting for spring mcu to intialize....')
        
        id = get_robot_id("../robot_config")

        dir_path = os.path.dirname(os.path.realpath(__file__))        

        json_file = dir_path + "/../robot_config/" + id + "/hand.config.json"
        self.config = json.load(open(json_file))
        
        # Parameters
        self.declare_parameter('has_spring_sensing', True)
        self.has_spring_sense = self.get_parameter('has_spring_sensing').get_parameter_value().bool_value

        if self.has_spring_sense:
            self.get_logger().info('Spring sensing enabled')
            try:
                self.spring_mcu = serial.Serial(port="/dev/teensy0", baudrate=115200)
            except:
                self.get_logger().warning("Cannot find /dev/teensy0\nTrying with ACM0")
            
            try:
                self.spring_mcu = serial.Serial(port="/dev/ttyACM0", baudrate=115200)
            except:
                self.get_logger().error("Cannot find /dev/ttyACM0")
                rclpy.shutdown()

            self.spring_order = self.config["sensing"]["spring"]["order"]
            self.spring_reverse_readout = self.config["sensing"]["spring"]["reverse"]

        self.thread = Thread(target=self.serial_readline)
        self.thread.daemon = True
        self.thread.start()

        # Spring sensing config
        if self.has_spring_sense:
            while hasattr(self, "spring_msg") == False:
                pass
            self.spring_publisher = self.create_publisher(JointState, 'sensing/spring/raw', rclpy.qos.qos_profile_sensor_data)
            self.spring_loop = self.create_timer(0.01, self.spring_loop_callback)

        self.get_logger().info('Starting spring sensor readout node')

    def serial_readline(self):
        while 1:
            if self.has_spring_sense:
                try:
                    while 1:
                        self._raw_spring = self.spring_mcu.readline().decode('utf-8')[:-2]
                        self.disect_spring_msg()
                        if self.spring_mcu.in_waiting == 0:
                            break
                except:
                    pass
         
    def disect_spring_msg(self):
        split_msg = self._raw_spring.split(",")

        values = []
        for i in range(len(split_msg) -1):
            if self.spring_reverse_readout == 1:
                val = 4091 - float(split_msg[i])
            else:
                val = float(split_msg[i])
            
            values.append(val)

        self.spring_msg = values

    def spring_loop_callback(self):
        if self.has_spring_sense and (len(self.spring_msg) == 6):

            names = []
            values_raw = []
            for name, index in self.spring_order.items():
                names.append(name)
                values_raw.append(self.spring_msg[index])
            
            msg = JointState()
            msg.name = names
            msg.position = values_raw
            self.spring_publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)

    node = SpringReadoutNode()

    rclpy.spin(node)
    
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

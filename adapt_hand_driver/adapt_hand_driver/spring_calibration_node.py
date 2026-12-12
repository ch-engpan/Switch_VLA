import os, json, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from .utility import get_robot_id
from copy import deepcopy as cp

class SpringCalibrationNode(Node):

    def __init__(self):
        super().__init__('spring_calibration_node')
        self.get_logger().info('Starting test node')
        
        self.hand_servo_names = ["Index_MCP", "Index_PIP_DIP", "Middle_MCP","Middle_PIP_DIP",
                                "Ring_MCP", "Ring_PIP_DIP", "Pinky_MCP",  "Pinky_PIP_DIP",
                                "Thumb_CMC1", "Thumb_CMC2", "Thumb_MCP", "Thumb_IP", "Finger_MCP_Spread"]
        
        id = get_robot_id("../robot_config")

        self.is_running = False

        dir_path = os.path.dirname(os.path.realpath(__file__))        

        self.motor_config_file = dir_path + "/../robot_config/" + id + "/hand.config.json"
        self.config = json.load(open(self.motor_config_file))
    
        self.raw_spring = {"Thumb_CMC1":None, "Thumb_CMC2":None, "Index_MCP":None, "Middle_MCP":None, "Ring_MCP":None, "Pinky_MCP":None}
        self.zero_spring = {"Thumb_CMC1":None, "Thumb_CMC2":None, "Index_MCP":None, "Middle_MCP":None, "Ring_MCP":None, "Pinky_MCP":None}
        self.comp_limit = {"Thumb_CMC1":None, "Thumb_CMC2":None, "Index_MCP":None, "Middle_MCP":None, "Ring_MCP":None, "Pinky_MCP":None}

        self.hand_servo_demand_publisher = self.create_publisher(JointState, 'hand/servo_demand', rclpy.qos.qos_profile_sensor_data)
        self.adapt_servo_subscriber = self.create_subscription(JointState, 'current_servo_data', self.servo_callback, rclpy.qos.qos_profile_sensor_data)
        self.spring_sensor_subscriber = self.create_subscription(JointState, 'sensing/spring/raw', self.spring_callback, rclpy.qos.qos_profile_sensor_data)

        while self.is_running == False:
            rclpy.spin_once(self)

        self.calibrate()

    def servo_callback(self, msg:JointState):
        self.is_running = True

    def spring_callback(self, msg:JointState):
        for name, pos in zip(msg.name, msg.position):
            self.raw_spring[name] = pos

    def calibrate(self):
        msg = JointState()
        msg.name = self.hand_servo_names
        msg.position = [10.0] * len(msg.name)

        self.hand_servo_demand_publisher.publish(msg)

        timer = time.time()
        while time.time() - timer < 2:
            rclpy.spin_once(self)

        for servo_name in self.raw_spring.keys():
            minmax = [100000,-100000]
            for _ in range(1):
                msg = JointState()
                msg.name = [servo_name]
                msg.position = [100.0]

                self.hand_servo_demand_publisher.publish(msg)
                
                timer = time.time()
                while time.time() - timer < 1.5:
                    rclpy.spin_once(self)
                    minmax[0] = min(minmax[0], cp(self.raw_spring[servo_name]))
                    minmax[1] = max(minmax[1], cp(self.raw_spring[servo_name]))
                
                msg = JointState()
                msg.name = [servo_name]
                msg.position = [10.0]

                self.hand_servo_demand_publisher.publish(msg)

                timer = time.time()
                while time.time() - timer < 1.5:
                    rclpy.spin_once(self)
                    minmax[0] = min(minmax[0], cp(self.raw_spring[servo_name]))
                    minmax[1] = max(minmax[1], cp(self.raw_spring[servo_name]))

            msg = servo_name + "  " + str(round(minmax[0])) + "  " + str(round(minmax[1])) + "\n"
            self.get_logger().info(msg)

            self.zero_spring[servo_name] = minmax[0]
            self.comp_limit[servo_name] = minmax[1] - minmax[0]

        self.config["sensing"]["spring"]["zero"] = self.zero_spring
        self.config["sensing"]["spring"]["comp_limit"] = self.comp_limit
        json_object = json.dumps(self.config, indent=4)
        with open(self.motor_config_file, "w") as outfile:
            outfile.write(json_object)

        raise SystemExit
            
def main(args=None):
    rclpy.init(args=args)

    node = SpringCalibrationNode()
    rclpy.spin(node)
    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()

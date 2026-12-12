import os, json, rclpy
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import JointState
from .utility import get_robot_id

class SpringCompensationNode(Node):

    def __init__(self):
        super().__init__('spring_compensation_node')
        self.get_logger().info('Starting spring compensation node')

        id = get_robot_id("../robot_config")

        dir_path = os.path.dirname(os.path.realpath(__file__))        

        json_file = dir_path + "/../robot_config/" + id + "/hand.config.json"
        self.config = json.load(open(json_file))
        
        self.adapt_servo_subscriber = self.create_subscription(JointState, 'current_servo_data', self.servo_callback, rclpy.qos.qos_profile_sensor_data)
        self.spring_sensor_subscriber = self.create_subscription(JointState, 'sensing/spring/raw', self.spring_callback, rclpy.qos.qos_profile_sensor_data)

        self.spring_treated_publisher = self.create_publisher(JointState, 'sensing/spring/treated', rclpy.qos.qos_profile_sensor_data)

        self.vel = {"Thumb_CMC1":None, "Thumb_CMC2":None, "Index_MCP":None, "Middle_MCP":None, "Ring_MCP":None, "Pinky_MCP":None}
        self.pos = {"Thumb_CMC1":None, "Thumb_CMC2":None, "Index_MCP":None, "Middle_MCP":None, "Ring_MCP":None, "Pinky_MCP":None}
        self.raw_spring = {"Thumb_CMC1":None, "Thumb_CMC2":None, "Index_MCP":None, "Middle_MCP":None, "Ring_MCP":None, "Pinky_MCP":None}
        self.starting_pos = {"Thumb_CMC1":None, "Thumb_CMC2":None, "Index_MCP":None, "Middle_MCP":None, "Ring_MCP":None, "Pinky_MCP":None}
        self.compensation = {"Thumb_CMC1":0, "Thumb_CMC2":0, "Index_MCP":0, "Middle_MCP":0, "Ring_MCP":0, "Pinky_MCP":0}

        self.compensation_limits = self.config["sensing"]["spring"]["comp_limit"]
        self.compensation_rate = self.config["sensing"]["spring"]["rate"]

        self.spring_zero = self.config["sensing"]["spring"]["zero"]
        self.vel_threshold = 10

        self.mainloop = self.create_timer(0.005, self.mainloop_callback) 

    def is_ready(self):
        cond1 = self.vel["Index_MCP"] is None
        cond2 = self.raw_spring["Index_MCP"] is None
        cond3 = self.starting_pos["Index_MCP"] is None
        
        if cond1 or cond2 or cond3:
            return False
        else:
            return True
            
    def spring_callback(self, msg:JointState):
        if self.raw_spring is None:
            self.raw_spring = {}

        for name, pos in zip(msg.name, msg.position):
            self.raw_spring[name] = pos

    def servo_callback(self, msg:JointState):
        for name, pos, vel in zip(msg.name, msg.position, msg.velocity):
            if name in self.vel.keys():
                self.vel[name] = round(vel)
                self.pos[name] = round(pos)
                
                if self.starting_pos[name] is None:
                    self.starting_pos[name] = self.pos[name]

    def mainloop_callback(self):
        if self.is_ready() == False:
            return

        msg = JointState()
        name = []
        position = []

        for motor in self.vel.keys():
            if np.abs(self.vel[motor]) > self.vel_threshold:
                mult = self.pos[motor] - self.starting_pos[motor]

                if self.compensation[motor] == 0 and np.sign(self.vel[motor]) < 0:
                    mult = 0
                if self.compensation[motor] == self.compensation_limits[motor] and np.sign(self.vel[motor]) > 0:
                    mult = 0

                if np.sign(self.vel[motor]) > 0:
                    rate = self.compensation_rate["forward"]
                else:
                    rate = self.compensation_rate["reverse"]

                self.compensation[motor] += mult * rate

                self.compensation[motor] = min(max(self.compensation[motor], 0), self.compensation_limits[motor])
            else:
                self.starting_pos[motor] = self.pos[motor]

            name.append(motor)
            position.append(self.raw_spring[motor] - self.compensation[motor] - self.spring_zero[motor])
        
        
        msg.name = name
        msg.position = position

        self.spring_treated_publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)

    node = SpringCompensationNode()
    rclpy.spin(node)
    node.destroy_node()
    
    rclpy.shutdown()


if __name__ == '__main__':
    main()
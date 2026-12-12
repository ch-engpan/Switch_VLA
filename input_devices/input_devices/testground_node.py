import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import time
import numpy as np
class HandToZeroNode(Node):
    def __init__(self):
        super().__init__('hand_to_zero_node')
        self.get_logger().info('Starting hand_to_zero_node node')
        self.hand_servo_names = ["Index_MCP", "Index_PIP_DIP",
                                 "Middle_MCP","Middle_PIP_DIP",
                                 "Ring_MCP", "Ring_PIP_DIP",
                                 "Pinky_MCP",  "Pinky_PIP_DIP",
                                 "Thumb_CMC1", "Thumb_CMC2", "Thumb_MCP", "Thumb_IP",
                                 "Finger_MCP_Spread"]
        self.hand_joint_names = ["Index_MCP", "Index_PIP", "Index_DIP", "Index_MCP_Spread",
                                 "Middle_MCP", "Middle_PIP", "Middle_DIP", "Middle_MCP_Spread",
                                 "Ring_MCP", "Ring_PIP", "Ring_DIP", "Ring_MCP_Spread",
                                 "Pinky_MCP", "Pinky_PIP", "Pinky_DIP", "Pinky_MCP_Spread",
                                 "Thumb_CMC1", "Thumb_CMC2", "Thumb_MCP", "Thumb_IP"]
        self.hand_servo_demand_publisher = self.create_publisher(JointState, '/adapt_1/hand/servo_demand', rclpy.qos.qos_profile_sensor_data)
        self.hand_joint_demand_publisher = self.create_publisher(JointState, '/adapt_1/hand/joint_demand', rclpy.qos.qos_profile_sensor_data)
        self.wrist_joint_demand_publisher = self.create_publisher(JointState, '/adapt_1/wrist/joint_demand', rclpy.qos.qos_profile_sensor_data)
        self.mainloop = self.create_timer(0.01, self.mainloop_callback)
        self.fwd = True
        self.timer = time.time()
    def mainloop_callback(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["Wrist_Pitch", "Wrist_Yaw"]
        t = time.time() - self.timer
        position = 20* np.sin(t*0.5) + 20
        msg.position = [position, 0.0]
        msg.position = [0.0, 0.0]
        self.wrist_joint_demand_publisher.publish(msg)
        # # if self.fwd:
        # #     target = 0.0
        # # else:
        # #     target = 80.0
        # # self.fwd = not self.fwd
        # # self.get_logger().info(str(target))
        t = time.time() - self.timer
        target = (0.5 * (np.sin(t * 1.5) + 1)) * 60
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.hand_joint_names
        #ros2 bag record -s mcap -o spring1 /adapt_2/est_joint_states /adapt_2/hand/joint_demand /adapt_2/current_servo_data /adapt_2/sensing/spring/treated /adapt_2/sensing/spring/raw
        pos = []
        for name in msg.name:
            # if name == "Index_PIP" or name == "Index_DIP":
            # if ("MCP" in name) and ("Spread" not in name):
            if name == "Index_MCP":
                pos.append(target)
            else:
                pos.append(0.0)
        msg.position = pos
        # msg.position = [0.0] * len(self.hand_servo_names)
        # self.hand_servo_demand_publisher.publish(msg)
        self.hand_joint_demand_publisher.publish(msg)
def main(args=None):
    rclpy.init(args=args)
    node = HandToZeroNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
if __name__ == '__main__':
    main()
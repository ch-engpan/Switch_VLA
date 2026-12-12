from geometry_msgs.msg import PoseStamped
from helper_functions.gamepad_functions import GamepadFunctions

from .teleop_helper_functions import posestamp_message_as_str
import time
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64MultiArray
from helper_functions.hand_regulator import HandRegulator
from .teleop_helper_functions import *

import rclpy
from rclpy.node import Node

from copy import deepcopy as cp

class ArmTeleopNode(Node):

    def __init__(self):
        super().__init__('arm_teleop_node')

        # Gamepad
        self.gp = GamepadFunctions()
        self.gamepad_subscriber = self.create_subscription(Joy, '/gamepad', self.gamepad_callback, 10)

        # Hand regulator
        self.hand_regulator = HandRegulator()

        # Main loop
        self.mainloop = self.create_timer(0.001, self.mainloop_callback) 
        self.transloop = self.create_timer(0.01, self.translation_callback) 

        # Publisher
        self.franka_pose_publisher = self.create_publisher(Float64MultiArray, '/franka/pose_demand', 10)
        self.wrist_servo_pos_publisher = self.create_publisher(Float64MultiArray, '/wrist/servo_demand', 10)

        # Subscriber
        self.franka_cartesian_pose_subscriber = self.create_subscription(Float64MultiArray, '/franka/pose', self.cart_pos_callback, 10)
        # self.target_translation_subscriber = self.create_subscription(Float64MultiArray, '/franka/translation_demand', self.translation_callback, 10)
        self.target_orientation_subscriber = self.create_subscription(Float64MultiArray, '/franka/orientation_demand',self.orientation_callback, 10)
        self.hand_wrist_servo_position_subscriber = self.create_subscription(Float64MultiArray, '/hand_wrist/servo_positions',self.hand_wrist_servo_callback, 10)

        # Variables
        self.translation_delta = [0.0, 0.0, 0.0]
        self.orientation_demand = None
        self.current_franka_pose = None
        self.current_hand_wrist_servo_pos = None

        self.last_translation_update = cp(time.time())
        self.last_orientation_update = cp(time.time())

        # Flags
        self.is_active = False

    def check_timer(self, which_axis, threshold = 0.5):
        if which_axis == "translation":
            which_timer = self.last_translation_update
        else:
            which_timer = self.last_orientation_update

        if time.time() - which_timer < threshold:
            return True
        else:
            return False
        
    def translation_callback(self):
        scale = 0.001

        if abs(self.gp.axis_data["Ly"]) > 0.3:
            self.translation_delta[2] += self.gp.axis_data["Ly"] * scale * -1

        if abs(self.gp.axis_data["Lx"]) > 0.3:
            self.translation_delta[1] += self.gp.axis_data["Lx"] * scale

        self.last_translation_update = cp(time.time())


    def orientation_callback(self, msg:Float64MultiArray):
        self.orientation_demand = msg
        self.last_orientation_update = cp(time.time())
        # print("asdf")

    def cart_pos_callback(self, msg:Float64MultiArray):
        self.current_franka_pose = msg

    def hand_wrist_servo_callback(self, msg:Float64MultiArray):
        self.current_hand_wrist_servo_pos = msg

    def gamepad_callback(self, gamepad_raw_msg:Joy):
        self.gp.convert_joy_msg_to_dictionary(gamepad_raw_msg)

    def is_trigger(self):
        is_trigger = False
        if abs(self.gp.axis_data["Lx"]) > 0.5 or abs(self.gp.axis_data["Ly"]) > 0.5:
            is_trigger = True

        return is_trigger
    
    def mainloop_callback(self):
        if (self.current_franka_pose is None) or (self.current_hand_wrist_servo_pos is None):
            return

        if (self.gp.button_data["L1"] == 1 or self.is_trigger()) and self.is_active == False:
            self.initial_pose = list(cp(self.current_franka_pose.data))
            self.initial_pose_wrist = [self.current_hand_wrist_servo_pos.data[13], self.current_hand_wrist_servo_pos.data[14]]
            self.is_active = True
            self.waiting_timer = cp(time.time())
            self.translation_delta = [0.0, 0.0, 0.0]
            print("reset")

        if self.gp.button_data["L1"] == 0 and (self.is_trigger() == False):
            self.is_active = False
            # print("zero")

        if self.is_active and (time.time() - self.waiting_timer > 0.5):
            target_pose = cp(self.initial_pose)
            target_wrist = cp(self.initial_pose_wrist)
            print_msg = "\n"

            if (self.translation_delta is not None) and self.check_timer("translation"):
                print_msg += "Translation  "
                for i in range(3):
                    target_pose[i] += cp(self.translation_delta[i])
                
            if (self.orientation_demand is not None) and self.check_timer("orientation"):
                print_msg += "Orientation  "
                for i in range(4):
                    target_pose[i+3] = cp(self.orientation_demand.data[i+3])
                
                for i in range(3):
                    target_pose[i] += self.orientation_demand.data[i]
                
                # Wrist!
                # Combine motor commands to pitch + yaw
                pitch, yaw = self.hand_regulator.wrist_motor_pos_to_pitch_yaw(target_wrist[0], target_wrist[1])
            
                pitch += cp(self.orientation_demand.data[7])
                yaw += cp(self.orientation_demand.data[8])

                left, right = self.hand_regulator.pitch_yaw_to_wrist_motor_pos(pitch, yaw)
                # Wrist
                wrist_msg = Float64MultiArray() 
                wrist_msg.data = [left, right]
                self.wrist_servo_pos_publisher.publish(wrist_msg)

            print_msg += "Publish!  "

            # Arm
            arm_msg = Float64MultiArray()
            arm_msg.data = target_pose
            self.franka_pose_publisher.publish(arm_msg)

            for t in target_pose:
                print(round(t, 2), end = ", ")
            # print([self.current_hand_wrist_servo_pos.data[13], self.current_hand_wrist_servo_pos.data[14]])

            # print(self.orientation_demand.data[7], self.orientation_demand.data[8])
            # print(left, right)
            print("")
            # print_msg += ("\n" + posestamp_message_as_str(target_pose))
            # self.get_logger().info(print_msg, throttle_duration_sec = 0.1)

def main():
    rclpy.init()
    node = ArmTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()



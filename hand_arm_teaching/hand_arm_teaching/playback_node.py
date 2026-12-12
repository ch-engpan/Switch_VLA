import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import Joy
from helper_functions.gamepad_functions import GamepadFunctions
from rcl_interfaces.msg import ParameterDescriptor
from .playback_functions import PlaybackArm, PlaybackHand
from copy import deepcopy as cp
import sys
import musicalbeeps
import time

class PlaybackNode(Node):

    def __init__(self):
        super().__init__('playback_node')

        self.gp = GamepadFunctions()
        self.play_arm = PlaybackArm()
        self.play_hand = PlaybackHand()

        # Parameters
        param_descriptor = ParameterDescriptor(description='Folder name for the trajectory')
        self.declare_parameter('rec_name', 'test', param_descriptor)

        # Publisher
        self.franka_pose_demand_publisher = self.create_publisher(Float64MultiArray, '/franka/pose_demand', 10)
        self.franka_stiffness_demand_publisher = self.create_publisher(Float64MultiArray, '/franka/stiffness_demand', 10)
        # self.tendon_pos_publisher = self.create_publisher(Float64MultiArray, '/tendon_position_demand', 10)
        self.hand_servo_pos_publisher = self.create_publisher(Float64MultiArray, '/hand/servo_demand', 10)
        self.wrist_servo_pos_publisher = self.create_publisher(Float64MultiArray, '/wrist/servo_demand', 10)


        # Subscriber
        self.mainloop = self.create_timer(0.001, self.mainloop_callback) 
        self.gamepad_subscriber = self.create_subscription(Joy, '/gamepad', self.gamepad_callback, 10)
        self.franka_pose_subscriber = self.create_subscription(Float64MultiArray, '/franka/pose', self.franka_pose_callback, 10)        
        # self.franka_pose_subscriber = self.create_subscription(Float64MultiArray, '/franka/euler_pose', self.franka_euler_pose_callback, 10)
        # self.tendon_position_subscriber = self.create_subscription(Float64MultiArray, '/hand_controller/tendon_positions', self.tendon_position_callback, 10)
        self.servo_position_subscriber = self.create_subscription(Float64MultiArray, '/hand_wrist/servo_positions', self.servo_position_callback, 10)

        selected_file_name = self.get_parameter('rec_name').value
        self.play_arm.set_file_directory(selected_file_name)
        self.commands = self.play_arm.get_command_json_file()

        self.number_of_commands = len(self.commands)
        self.next_command_num = 0

        demand_stiffness = Float64MultiArray()
        demand_stiffness.data = [400.0, 400.0, 400.0, 30.0, 30.0, 30.0, 0.0]
        self.franka_stiffness_demand_publisher.publish(demand_stiffness)

        # Music
        self.beeper = musicalbeeps.Player(volume = 1, mute_output = True)
        
        # Initial values
        self.servo_position = None
        self.franka_pose = None
        self.is_ready = False
        self.is_timer = False


        # Instructions
        print("\nSelected file:", selected_file_name)
        print("\nLoading ...")

    def servo_position_callback(self, servo_position:Float64MultiArray):
        self.servo_position = servo_position

    def franka_pose_callback(self, pose:Float64MultiArray):
        self.franka_pose = pose

    def gamepad_callback(self, gamepad_raw_msg:Joy):
        self.gp.convert_joy_msg_to_dictionary(gamepad_raw_msg)

    def combine_arm_and_wrist_pose(self):
        combined = Float64MultiArray()
        combined.data = list(self.franka_pose.data) + [self.servo_position.data[13], self.servo_position.data[14]]

        return combined

    def mainloop_callback(self):
        if (self.franka_pose is not None) and (self.servo_position is not None) and (self.is_ready == False):
            self.is_ready = True
            print("\n---\nPress 'circle': start playback\n---\n")
            self.beeper.play_note("A", 0.5)

        # if self.is_ready and self.gp.if_button_pressed("circle"):
        if self.gp.button_data["R1"] == 1:
        # if self.gp.if_button_pressed("circle"):
            self.get_logger().info("\nGetting commands json\n", throttle_duration_sec = 0.01)

            if self.is_timer and (time.time() - self.timer < self.duration):
                return
            else:
                self.is_timer = False

            # Next command
            cmd = self.commands[self.next_command_num]

            if cmd["type"] == "arm" or cmd["type"] == "hand":
                self.beeper.play_note("C", 0.5)

            if cmd["type"] == "arm":
                if "velocity" in cmd.keys():
                    vel = cmd["velocity"]
                else:
                    vel = 0.05 #0.12
                self.play_arm.play_arm_trajectory(cmd, self.combine_arm_and_wrist_pose(), self.franka_pose_demand_publisher, self.wrist_servo_pos_publisher, default_vel = vel)
                
            elif cmd["type"] == "hand":
                only_hand = Float64MultiArray()
                only_hand.data = self.servo_position.data[:13]
                self.play_hand.playback_with_options(cmd, only_hand, self.hand_servo_pos_publisher, default_vel = 90)
                
            elif cmd["type"] == "arm setting":
                self.play_arm.apply_high_level_settings(cmd, self.franka_stiffness_demand_publisher)

            elif cmd["type"] == "delay":
                self.is_timer = True
                self.timer = cp(time.time())
                self.duration = cmd["time"]

            self.next_command_num += 1
            if self.next_command_num < self.number_of_commands:
                # self.beeper.play_note("A", 0.2)
                pass
            else:
                print("End of commands")
                self.beeper.play_note("C", 0.5)
                sys.exit()

def main(args=None):
    rclpy.init(args=args)

    playback_node = PlaybackNode()

    rclpy.spin(playback_node)

    playback_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
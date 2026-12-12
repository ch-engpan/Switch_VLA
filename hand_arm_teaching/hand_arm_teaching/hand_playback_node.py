import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import Joy
from helper_functions.gamepad_functions import GamepadFunctions
from rcl_interfaces.msg import ParameterDescriptor
from .playback_functions import PlaybackHand
from copy import deepcopy as cp
from helper_functions.utility import Key

class HandPlaybackNode(Node):

    def __init__(self):
        super().__init__('playback_node')

        self.gp = GamepadFunctions()
        self.play_hand = PlaybackHand()

        self.key = Key()

        # Publisher
        self.hand_servo_pos_publisher = self.create_publisher(Float64MultiArray, '/hand/servo_demand', rclpy.qos.qos_profile_sensor_data)

        # Subscriber
        self.mainloop = self.create_timer(0.001, self.mainloop_callback) 
        self.gamepad_subscriber = self.create_subscription(Joy, '/gamepad', self.gamepad_callback, rclpy.qos.qos_profile_sensor_data)
        self.servo_position_subscriber = self.create_subscription(Float64MultiArray, '/hand_wrist/servo_positions', self.servo_position_callback, 10)

        # Initial values
        self.servo_position = None  

        self.print_menu()

    def print_menu(self):
        print("\n---\nPress 'circle' for playback\n---\n")

    def servo_position_callback(self, servo_position:Float64MultiArray):
        servo_position.data = servo_position.data[:13]
        self.servo_position = servo_position

    def gamepad_callback(self, gamepad_raw_msg:Joy):
        self.gp.convert_joy_msg_to_dictionary(gamepad_raw_msg)

    def mainloop_callback(self):
        if self.servo_position is not None:
            if self.gp.if_button_pressed("circle"):
            # if self.key.keyPress == "y":
                # input()
                # input()
                self.play_hand.select_and_playback(self.servo_position, self.hand_servo_pos_publisher, vel = 80)
                self.print_menu()

def main(args=None):
    rclpy.init(args=args)

    hand_playback_node = HandPlaybackNode()

    rclpy.spin(hand_playback_node)

    hand_playback_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
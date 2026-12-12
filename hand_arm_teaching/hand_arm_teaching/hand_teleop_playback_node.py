import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Float64
from .playback_functions import PlaybackHand

class HandTeleopPlaybackNode(Node):

    def __init__(self):
        super().__init__('hand_teleop_playback_node')

        self.play_hand = PlaybackHand()

        # Publisher
        self.hand_servo_pos_publisher = self.create_publisher(Float64MultiArray, '/hand/servo_demand', rclpy.qos.qos_profile_sensor_data)

        # Subscriber
        self.teleop_percentage = self.create_subscription(Float64, '/grasp_percentage', self.teleop_playback, 10)

    def teleop_playback(self, msg:Float64):
        servo_positions = self.play_hand.interpolate_multiple_waypoints("grasp1", msg.data)

        output = Float64MultiArray()
        output.data = servo_positions
        self.hand_servo_pos_publisher.publish(output)
        print("'/hand/servo_demand'", output.data)

def main(args=None):
    rclpy.init(args=args)

    hand_teleop_playback_node = HandTeleopPlaybackNode()

    rclpy.spin(hand_teleop_playback_node)

    hand_teleop_playback_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
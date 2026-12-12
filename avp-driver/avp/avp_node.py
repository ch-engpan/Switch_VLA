import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation as R
from helper_functions.utility import broadcast_tf
import rclpy.qos
from tf2_ros import TransformBroadcaster
from sensor_msgs.msg import Joy, JointState
from helper_functions.gamepad_functions import GamepadFunctions
from avp_stream import VisionProStreamer
from std_msgs.msg import Float64MultiArray, Float64
from .teleop import get_hand_joints
import time
import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

class AVPNode(Node):


    """
    [WARN] [1753918007.983874290] [avp_node]: New subscription discovered on topic '/adapt_1/hand/joint_demand', requesting incompatible QoS. No messages will be sent to it. Last incompatible policy: RELIABILITY
    [WARN] [1753918006.224234268] [rosbridge_websocket]: New publisher discovered on topic '/adapt_1/hand/joint_demand', offering incompatible QoS. No messages will be received from it. Last incompatible policy: RELIABILITY
    
    """

    def __init__(self):
        super().__init__('avp_node')
        
        # which hand
        self.which_hand = "right"
        hand_ID = {"right":1, "left":2}
        self.lr = {"right":"r", "left":"l"}

        # tf related
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Publisher
        self.binary_operation_publisher = self.create_publisher(Float64, '/grasp_percentage', 10)


        # Hand publisher
        fast_qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,  # don't wait for ack
        history=HistoryPolicy.KEEP_LAST,
        depth=1
        )

        self.hand_joint_demand_publisher = self.create_publisher(
            JointState,
            f'/adapt_{hand_ID[self.which_hand]}/hand/joint_demand',
            fast_qos
        )

        self.wrist_joint_demand_publisher = self.create_publisher(
            JointState,
            f'/adapt_{hand_ID[self.which_hand]}/wrist/joint_demand',
            fast_qos
        )

        
        # self.hand_joint_demand_publisher = self.create_publisher(JointState, '/adapt_' + str(hand_ID[self.which_hand]) + '/hand/joint_demand', rclpy.qos.qos_profile_sensor_data)
        # self.wrist_joint_demand_publisher = self.create_publisher(JointState, '/adapt_' + str(hand_ID[self.which_hand]) + '/wrist/joint_demand', rclpy.qos.qos_profile_sensor_data)

        # avp related
        avp_ip = "172.20.10.4"
        # avp_ip = "192.168.0.101"
        avp_ip = "192.168.0.100"
        # avp_ip = "192.168.218.253"

        self.avp = VisionProStreamer(ip = avp_ip, record = True)
        self.wrist_pose_publisher = self.create_publisher(Float64MultiArray, '/wrist/avp_demand', rclpy.qos.qos_profile_sensor_data)

        # Gamepad
        self.gp = GamepadFunctions()
        self.gamepad_subscriber = self.create_subscription(Joy, '/gamepad', self.gamepad_callback, rclpy.qos.qos_profile_sensor_data)

        # Main loop
        self.mainloop = self.create_timer(0.01, self.mainloop_callback) 

        self.latest = {}


        # x13 0.0
        self.gp_R2_pressed = False

    
    def pinch_dist_to_percentage(self, dist):
        max_dist = 0.1
        min_dist = 0.01

        dist = max(min_dist, min(max_dist, dist))

        percentage = (1/(min_dist - max_dist)) * (dist - max_dist)
        
        return percentage
    
    def broadcast_avp_frame(self, base_name, frame_name, data, broadcast = False):
        rot_matrix = data[:3,:3]
        trans = data[:3, 3]

        quat = R.as_quat(R.from_matrix(rot_matrix))

        if broadcast:
            broadcast_tf(base_name, frame_name, trans, quat, self.tf_broadcaster, self.get_clock().now().to_msg())

        self.latest[frame_name] = [trans, quat]

    def gamepad_callback(self, gamepad_raw_msg:Joy):
        self.gp.convert_joy_msg_to_dictionary(gamepad_raw_msg)

    def mainloop_callback(self):
        r = self.avp.latest

        self.broadcast_avp_frame("world", "wrist_l", r["left_wrist"][0], broadcast = False)
        self.broadcast_avp_frame("world", "wrist_r", r["right_wrist"][0], broadcast = False)

        fingers = ["Base", "Thumb_CMC", "Thumb_MCP", "Thumb_IP", "Thumb_TIP",
                   "Index_Base", "Index_MCP", "Index_PIP", "Index_DIP", "Index_TIP",
                   "Middle_Base", "Middle_MCP", "Middle_PIP", "Middle_DIP", "Middle_TIP",
                   "Ring_Base", "Ring_MCP", "Ring_PIP", "Ring_DIP", "Ring_TIP",
                   "Pinky_Base", "Pinky_MCP", "Pinky_PIP", "Pinky_DIP", "Pinky_TIP"]
        
        for i, name in enumerate(fingers):
            if name != "none":
                self.broadcast_avp_frame("wrist_" + self.lr[self.which_hand], name + "_"  + self.lr[self.which_hand], r[self.which_hand + "_fingers"][i], broadcast = False)
        
        est_hand_pos = get_hand_joints(self.latest, which_hand = self.which_hand)
        
        # print("self.latest: ", self.latest)

        """
        {'Index_MCP_Spread': 0.13654526631573982, 'Index_MCP': 24.261417501915584, 'Index_PIP': 29.468266163307355, 'Index_DIP': 14.47689221284096, 
        'Middle_MCP_Spread': 1.220778803961894, 'Middle_MCP': 2.1888398693288953, 'Middle_PIP': 48.62475349177209, 'Middle_DIP': 23.378959433736494, 
        'Ring_MCP_Spread': 0.3453688919740142, 'Ring_MCP': 6.773242212643234, 'Ring_PIP': 45.06593176315497, 'Ring_DIP': 16.47934045034999, 
        'Pinky_MCP_Spread': 0.3120284048576056, 'Pinky_MCP': 18.636162601764667, 'Pinky_PIP': 29.017270283681974, 'Pinky_DIP': 13.518319823159766, 
        'Thumb_CMC1': 52.9175689923151, 'Thumb_CMC2': 41.19988663568608, 'Thumb_MCP': 28.131269037000582, 'Thumb_IP': 18.786976079306264}

        """

        # print(est_hand_pos)
        # print("====",  round(est_hand_pos["Index_MCP_Spread"]), round(est_hand_pos["Middle_MCP_Spread"]), round(est_hand_pos["Ring_MCP_Spread"]), round(est_hand_pos["Pinky_MCP_Spread"]))

        if self.gp.button_data["L1"] == 1:
            
            tele_binary = False

            if not tele_binary:
            # avp --> full hand teleop
                output = JointState()
                output.header.stamp = self.get_clock().now().to_msg()
                output.position = list(est_hand_pos.values())
                output.name = list(est_hand_pos.keys())    
                self.hand_joint_demand_publisher.publish(output)

                # dummy binary signal
                msg = Float64()
                msg.data = -1.0
                self.binary_operation_publisher.publish(msg)
            else:
                # avp --> binary operation
                msg = Float64()
                msg.data = self.pinch_dist_to_percentage(r[self.which_hand + "_pinch_distance"])
                self.binary_operation_publisher.publish(msg)

            self.get_logger().info("publishing")

        else:
            # back to initial pose
            ######################
            if self.gp.button_data["L1"] != 1:
            # if True:
                if self.gp.button_data["R2"] == 1:
                    if self.gp_R2_pressed == False:
                        self.gp_R2_pressed = True
                        self.R2_t = time.time()
                    else:
                        if time.time() - self.R2_t > 1 :
                            # raw_demand = cp(self.current_servo_position)
                            # print("self.raw[:6]", self.raw[:6])
                            self.backinit_step += 1
                            
                            # print("Resetting arm to initial pose  percentage ", self.backinit_step/self.backinit_steps)
                            print("Resetting arm to initial pose  percentage ", self.backinit_step)
                            output = JointState()
                            output.header.stamp = self.get_clock().now().to_msg()
                            output.name = list(est_hand_pos.keys())  
                            # print("output.name ", output.name )
                            output.position = list( np.array([0.0] * len(output.name), dtype=np.float64))
                            # print("output.position ", output.position)
                            t0 = time.time()
                            self.hand_joint_demand_publisher.publish(output)
                            print("time publishing hand demand: ", time.time() - t0)

                            if time.time() - t0 > 0.2:
                                print("+++++++++++++++++++++++++++++++++++")
                                # time.sleep(2)

                            output = JointState()
                            output.header.stamp = self.get_clock().now().to_msg()
                            output.name = ["Wrist_Pitch", "Wrist_Yaw"]      
                            output.position =  list( np.array([0.0] * len(output.name), dtype=np.float64))
                            t0 = time.time()
                            self.wrist_joint_demand_publisher.publish(output)
                            print("time publishing wrist demand: ", time.time() - t0)
                            if time.time() - t0 > 0.2:
                                print("+++++++++++++++++++++++++++++++++++")
                                # time.sleep(2)
                            # print(" backinit_step ", self.backinit_step)
                else:
                    self.gp_R2_pressed = False
                    self.backinit_step = 0
            ######################

        if self.which_hand == "right":
            quat = list(self.latest["wrist_r"][1])
            trans = list(self.latest["wrist_r"][0])

        else:
            raw_m = R.from_quat(list(self.latest["wrist_l"][1])).as_matrix()
            adjust_rot_m1 = R.from_euler("z", -180, degrees=True).as_matrix()
            base_m = np.matmul(raw_m, adjust_rot_m1)
            quat = list(R.from_matrix(base_m).as_quat())
            trans = list(self.latest["wrist_l"][0])
            
        msg = Float64MultiArray()
        msg.data = trans + quat
        self.wrist_pose_publisher.publish(msg)


def main():
    rclpy.init()
    node = AVPNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()



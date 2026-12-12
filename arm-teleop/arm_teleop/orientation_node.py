from geometry_msgs.msg import TransformStamped, PoseStamped
from helper_functions.gamepad_functions import GamepadFunctions

import numpy as np
from sensor_msgs.msg import Joy

from std_msgs.msg import Float32MultiArray, Int32MultiArray, Float64MultiArray
from .teleop_helper_functions import broadcast_tf, get_relative_quaternion, get_series_quaternion

from scipy.spatial.transform import Rotation as R
from scipy.spatial.transform import Slerp

import rclpy
from rclpy.node import Node

from copy import deepcopy as cp
import time

from tf2_ros import TransformBroadcaster
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

class OrientationNode(Node):

    def __init__(self):
        super().__init__('orientation_node')

        # Gamepad
        self.gp = GamepadFunctions()
        self.gamepad_subscriber = self.create_subscription(Joy, '/gamepad', self.gamepad_callback, 10)

        # tf related
        self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Main loop
        self.mainloop = self.create_timer(0.001, self.mainloop_callback) 
        self.calc_loop = self.create_timer(0.035, self.calcloop_callback) 

        # Subscriber
        self.manus_skeleton_subscriber = self.create_subscription(Float32MultiArray, '/manus/imu', self.manus_imu_callback, 10)
        self.franka_cartesian_pose_subscriber = self.create_subscription(Float64MultiArray, '/franka/pose', self.cart_pos_callback, 10)
        self.imu_subscriber = self.create_subscription(Int32MultiArray, '/raw_imu_data', self.wrist_imu_callback, 1)
        
        
        # Publisher
        self.target_orientation_publisher = self.create_publisher(Float64MultiArray, '/franka/orientation_demand', 10)

        # Variables
        self.calibration_stage = 0
        self.target_hand_orientation = None
        self.current_franka_pose = None
        self.calibration_timer = cp(time.time())
        self.manus_q = None
        self.wrist_q = None
        self.wrist_base = None
        self.palm_base = None

        # Parameters
        self.DAMPING = 0.95

    def cart_pos_callback(self, msg:Float64MultiArray):
        self.current_franka_pose = msg

    def manus_imu_callback(self, msg:Float32MultiArray):
        self.manus_q = msg.data

    def wrist_imu_callback(self, raw: Int32MultiArray):
        self.wrist_q = np.array([raw.data[0], raw.data[1], raw.data[2], raw.data[3]], dtype=float) / 10000

    def calcloop_callback(self):
        if (self.manus_q is None) or (self.wrist_q is None):
            return

        rotate_z = R.from_euler("z", 45, degrees=True)
        q0 = rotate_z.as_quat()
        broadcast_tf(self, "panda_link8", "temp1", [0.0, 0.0, 0.1], q0)

        rotate_z90 = R.from_euler("z", -90, degrees=True)
        q1 = rotate_z90.as_quat()
        broadcast_tf(self, "temp1", "hand_frame", [0.0, 0.0, 0.0], q1)

        qp = cp(self.manus_q)
        qw = cp(self.wrist_q)
        # print(qw)

        # Start of calibration
        if self.calibration_stage == 1 or self.calibration_stage == 2:
            self.wrist_base = np.array([qw[0], qw[1], qw[2], qw[3]*-1], dtype = float)
            self.palm_base = np.array([qp[0], qp[1], qp[2], qp[3]*-1], dtype = float)

            broadcast_tf(self, "hand_frame", "new_base", [0.0, 0.0, 0.0], [qw[0], qw[1], qw[2], qw[3]*-1])
            broadcast_tf(self, "hand_frame", "new_base_palm", [0.0, 0.0, 0.0], [qp[0], qp[1], qp[2], qp[3]*-1])
            try:
                t = self.tf_buffer.lookup_transform("world", "new_base", rclpy.time.Time())
                tp = self.tf_buffer.lookup_transform("world", "new_base_palm", rclpy.time.Time())
                ee_to_hand = self.tf_buffer.lookup_transform("hand_frame", "panda_link8", rclpy.time.Time())
                self.ee_to_hand_trans = [ee_to_hand.transform.translation.x, ee_to_hand.transform.translation.y, ee_to_hand.transform.translation.z]
                self.ee_to_hand_ori = [ee_to_hand.transform.rotation.x, ee_to_hand.transform.rotation.y, ee_to_hand.transform.rotation.z, ee_to_hand.transform.rotation.w]
            except:
                print("[Step 1] Waiting for new_base broadcast")
                return
            
            self.world_to_wrist_root_trans = [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z]
            self.world_to_wrist_root_ori = [t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w]
            
            self.world_to_palm_root_ori = [tp.transform.rotation.x, tp.transform.rotation.y, tp.transform.rotation.z, tp.transform.rotation.w]
            
            self.target_hand_orientation = cp(qw)
            self.static_franka_pose = cp(self.current_franka_pose)
            self.calibration_stage += 1
        
        # Mid calibration
        if self.calibration_stage >= 3:               
            broadcast_tf(self, "world", "new_base_wrt_world", self.world_to_wrist_root_trans, self.world_to_wrist_root_ori)
            broadcast_tf(self, "world", "new_base_palm_wrt_world", self.world_to_wrist_root_trans, self.world_to_palm_root_ori)
            
            broadcast_tf(self, "new_base_wrt_world", "wrist_wrt_world", [0.0, 0.0, 0.0], qw)
            broadcast_tf(self, "wrist_wrt_world", "ee_pos", self.ee_to_hand_trans, self.ee_to_hand_ori)

            broadcast_tf(self, "new_base_palm_wrt_world", "palm_wrt_world", [0.0, 0.0, 0.0], qp)

            # Interpolate hand orientation
            if self.target_hand_orientation is None:
                self.target_hand_orientation = cp(qw)
            else:
                # Apply damping by linear interpolation
                slerp = Slerp([0, 1], R.from_quat([qw, self.target_hand_orientation]))
                target_R = slerp([self.DAMPING])
                target_hand_orientation = target_R.as_quat()[0]

                self.target_hand_orientation = cp(target_hand_orientation)

                broadcast_tf(self, "new_base_wrt_world", "target_q_wrt_world", [0.0, 0.0, 0.0], target_hand_orientation)
                broadcast_tf(self, "target_q_wrt_world", "ee_pos2", self.ee_to_hand_trans, self.ee_to_hand_ori)

                # get end effector position wrt world
                try:
                    # target_wrt_world = self.tf_buffer.lookup_transform("world", "target_q_wrt_world", rclpy.time.Time())
                    target_wrt_world = self.tf_buffer.lookup_transform("world", "ee_pos2", rclpy.time.Time())
                except:
                    print("[Step 2] Waiting for target_q_wrt_world broadcast")
                    return
                self.calibration_stage = 4

        # If all processes are ready, get the arm position, and update the 
        if self.calibration_stage == 4:
            target_pose = list(cp(self.current_franka_pose.data))

            target_pose[0] = target_wrt_world.transform.translation.x - self.static_franka_pose.data[0]
            target_pose[1] = target_wrt_world.transform.translation.y - self.static_franka_pose.data[1]
            target_pose[2] = target_wrt_world.transform.translation.z - self.static_franka_pose.data[2]

            target_pose[3] = target_wrt_world.transform.rotation.x
            target_pose[4] = target_wrt_world.transform.rotation.y
            target_pose[5] = target_wrt_world.transform.rotation.z
            target_pose[6] = target_wrt_world.transform.rotation.w

            # Difference between wrist and palm
            try:
                wrist_calib = self.tf_buffer.lookup_transform("world", "wrist_wrt_world", rclpy.time.Time())
                palm_calib = self.tf_buffer.lookup_transform("world", "palm_wrt_world", rclpy.time.Time())
        
                wrist_calib_q = [wrist_calib.transform.rotation.x, wrist_calib.transform.rotation.y, wrist_calib.transform.rotation.z, wrist_calib.transform.rotation.w]
                palm_calib_q = [palm_calib.transform.rotation.x, palm_calib.transform.rotation.y, palm_calib.transform.rotation.z, palm_calib.transform.rotation.w]
            
                diff = get_relative_quaternion(wrist_calib_q, palm_calib_q).as_euler("zyx", degrees = True)
                
                for d in diff:
                    print(round(d, 2), end = ", ")
                print("")

                target_pose.append(diff[2])
                target_pose.append(diff[1] * -1)

                out_msg = Float64MultiArray()
                out_msg.data = target_pose
                self.target_orientation_publisher.publish(out_msg)
        
            except:
                pass


    def gamepad_callback(self, gamepad_raw_msg:Joy):
        self.gp.convert_joy_msg_to_dictionary(gamepad_raw_msg)

    def mainloop_callback(self):
        if self.gp.button_data["L1"] == True and self.calibration_stage == 0 and (self.current_franka_pose is not None):
            self.calibration_stage = 1
            
        if self.gp.button_data["L1"] == False and self.calibration_stage > 0:
            self.calibration_stage = 0


def main():
    rclpy.init()
    node = OrientationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()



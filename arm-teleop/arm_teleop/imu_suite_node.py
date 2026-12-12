from geometry_msgs.msg import TransformStamped, PoseStamped
from helper_functions.gamepad_functions import GamepadFunctions

import numpy as np
from sensor_msgs.msg import Joy

from helper_functions.utility import Key

from std_msgs.msg import Float32MultiArray, Int32MultiArray
from scipy.spatial.transform import Rotation as R
from scipy.spatial.transform import Slerp

from .teleop_helper_functions import broadcast_tf, get_relative_quaternion, get_series_quaternion

import rclpy
from rclpy.node import Node

from copy import deepcopy as cp
import time

from tf2_ros import TransformBroadcaster
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

class OrientationNode(Node):

    def __init__(self):
        super().__init__('imu_suite_node')

        # tf related
        self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_buffer = Buffer()#cache_time=rclpy.duration.Duration(seconds=10))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Subscriber
        self.imu_subscriber = self.create_subscription(Int32MultiArray, '/raw_imu_data', self.imu_callback, 1)
        
        # Publisher
        # self.target_orientation_publisher = self.create_publisher(PoseStamped, '/franka/orientation_demand', 10)

        # Variables
        # self.calibration_stage = 0
        # self.target_hand_orientation = None
        # self.current_franka_pose = None
        # self.calibration_timer = cp(time.time())

        # Parameters
        # self.DAMPING = 0.95

        # Main loop
        self.mainloop = self.create_timer(0.001, self.mainloop_callback) 

        self.key = Key()
        self.is_calib = 0
        self.elbow_calib = 0
        self.new_orientation = [None, None, None, None]
        self.raw_q = [None, None, None, None]
        self.calib_q = [None, None, None, None]

    def imu_callback(self, raw):
        for i, which_sensor in enumerate([0, 1, 2, 3]):
            q = np.array(
                [
                    raw.data[which_sensor*4],
                    raw.data[which_sensor*4 + 1],
                    raw.data[which_sensor*4 + 2],
                    raw.data[which_sensor*4 + 3]
                 ], 
                 dtype=float) / 10000
            
            self.raw_q[i] = q
            broadcast_tf(self, "world", "imu" + str(i), [0.0, 0.0, i * 0.1], q)
            
        # try:
        #     rel = get_relative_quaternion(self.raw_q[0], self.raw_q[1]).as_quat()
        #     broadcast_tf(self, "world", "imu0_1", [0.0, 0.0, 0.15], rel)
        # except:
        #     pass
        
        # try:
        #     x = get_series_quaternion(self.zero_shoulder, self.raw_q[1])
        #     rotate_z = R.from_euler("y", -90, degrees=True)
        #     q0 = rotate_z.as_quat()

        #     broadcast_tf(self, "world", "rot", [0.0, 0.0, 0.0], q0)
        #     broadcast_tf(self, "rot", "shoulder", [0.0, 0.0, 0.0], x)

        #     # rotate_z = R.from_euler("x", 45, degrees=True)
        #     # q0 = rotate_z.as_quat()
        #     # broadcast_tf(self, "shoulder", "elbow_temp1", [0.2, 0.0, 0.0], q0)

        #     rel = get_relative_quaternion(self.raw_q[2], self.raw_q[1]).as_quat()
        #     x = get_series_quaternion(self.zero_elbow, rel)
        #     broadcast_tf(self, "shoulder", "elbow", [0.2, 0.0, 0.0], x)

        #     broadcast_tf(self, "elbow", "wrist", [0.2, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0])
        # except:
        #     pass


    def mainloop_callback(self):
        if self.key.keyPress == "e":            
            self.zero_shoulder = cp(self.raw_q[1])
            self.zero_shoulder[3] *= -1
            
            rel = get_relative_quaternion(self.raw_q[2], self.raw_q[1]).as_quat()
            self.zero_elbow = cp(rel)
            self.zero_elbow[3] *= -1


            # r = R.from_quat(self.raw_q[2])
            # r_mat = r.as_matrix()
            # self.vec = np.matmul(r_mat, np.array([0,0,1]))

            # print(self.vec)


        # if self.key.keyPress == "0" and self.is_calib == 0:
        #     self.is_calib = 1
        #     for i in range(4):
        #         broadcast_tf(self, "world", "new_base" + str(i), [0.0, 0.0, 0.0], [self.raw_q[i][0], self.raw_q[i][1], self.raw_q[i][2], self.raw_q[i][3]*-1])
        #         print("trying..")
        #         try:
        #             t = self.tf_buffer.lookup_transform("world", "new_base" + str(i), rclpy.time.Time())
        #             self.new_orientation[i] = [t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w]
        #         except:
        #             print("Waiting for new_base broadcast", time.time())
        #             self.is_calib = 0
        #             continue

        # if self.is_calib == 1:
        #     for i in range(4):
        #         self.calib_q[i] = get_series_quaternion(self.new_orientation[i], self.raw_q[i])
        #         broadcast_tf(self, "world", "calib" + str(i), [0.0, 0.0, i * 0.1], self.calib_q[i])

        #     # Try to get relative motion between frame 2 and 2
        #     r3_2 = get_relative_quaternion(self.calib_q[3], self.calib_q[2])
        #     broadcast_tf(self, "world", "rel3-2", [0.0, 0.0, 0.25], r3_2.as_quat())

        #     # get the y-component of the relative transform
        #     rotvec = r3_2.as_rotvec(degrees=True)

        #     computable = False
        #     for value in rotvec:
        #         if abs(value) > 10:
        #             computable = True
            
        #     if computable:
        #         print(rotvec / np.linalg.norm(rotvec))
        # try:
        #     for i in range(4):
        #         broadcast_tf(self, "world", "base" + str(i), [0.0, 0.0, i * 0.1], self.new_orientation[i])
        #         broadcast_tf(self, "base" + str(i), "calib" + str(i), [0.0, 0.0, 0.0], self.raw_q[i])

        #     print("calib", self.tf_buffer.can_transform("world","imu1" ,rclpy.time.Time()) , 
        #           self.tf_buffer.can_transform("world","base" ,rclpy.time.Time()),
        #           self.tf_buffer.can_transform("world","calib1" ,rclpy.time.Time()))
        # except:
        #     pass
            
                

def main():
    rclpy.init()
    node = OrientationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()



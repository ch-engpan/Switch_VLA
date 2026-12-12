import roslibpy
import sys
import cv2
import time
from sensor_msgs.msg import Joy, JointState
from helper_functions.gamepad_functions import GamepadFunctions
from scipy.spatial.transform import Rotation as R
# import rclpy
import os
from scipy.spatial.transform import Rotation
from copy import deepcopy as cp
from std_msgs.msg import Float64MultiArray
import numpy as np
import json

from PIL import Image
from camera_primary import set_manual_exposure, set_camera, show_camera_properties
from wrist_camera import find_closest_object_center, set_manual_exposure_wrist, set_camera_wrist
from roslibpy import Message
from std_msgs.msg import Header
from knob_reader import Knob


class Bridge_control:

    def __init__(self) -> None:

        self.ros_client = roslibpy.Ros(host='localhost', port=9090)
        self.ros_client.run()

        self.gp = GamepadFunctions()


        # # Publishers -----------------------------------------
        self.franka_pose_publisher = roslibpy.Topic(self.ros_client, '/franka/pose_demand', 'std_msgs/Float64MultiArray')
        self.franka_pose_publisher.advertise()


        self.franka_pose_subscriber = roslibpy.Topic(self.ros_client, '/franka/pose', 'std_msgs/Float64MultiArray')
        self.franka_pose_subscriber.subscribe(self.franka_pose_callback)



    def franka_pose_callback(self, msg):
        # self.franka_pose = msg["data"]
        self.franka_pose = msg
        # print("Franka Pose:", self.franka_pose)

    def publish_franka_pose(self, pose):
        # convert to numpy.float64
        pose = np.array(pose, dtype=np.float64)
        pose = pose.tolist() 
        # Create a message
        message = roslibpy.Message({'data': pose})
        self.franka_pose_publisher.publish(message)

bridge = Bridge_control()

time.sleep(1)

time_start = time.time()    
while time.time() - time_start < 2000:
    time.sleep(0.1)
    print("Franka Pose:", bridge.franka_pose)
    pose_demand = []
    for i in range(7):
        pose_demand.append(bridge.franka_pose['data'][i])

    pose_demand[0]-=0.01
    pose_demand[1]+=0.01

    bridge.publish_franka_pose(pose_demand)

    input("Press Enter to continue...")
import roslibpy
import sys
import cv2
import time
from sensor_msgs.msg import Joy
from helper_functions.gamepad_functions import GamepadFunctions
#import rclpy
import os
from camera_primary import set_manual_exposure, set_camera, show_camera_properties
from wrist_camera import  set_manual_exposure_wrist, set_camera_wrist
import numpy as np
import base64
from camera_pi_receiver_oneCam import Receive_cameras
from copy import deepcopy as cp
from soft_fingers.finger_motor_controller import DynamixelController
from soft_fingers.avp_readout import AVP, get_unit_vector
from soft_fingers.teleop_soft_fingers import Teleoperator

class Bridge_record:

    def __init__(self) -> None:

        self.ros_client = roslibpy.Ros(host='localhost', port=9090)
        self.ros_client.run()

        self.gp = GamepadFunctions()

        # Subscribers
        self.grasp_percentage_subscriber = roslibpy.Topic(self.ros_client, '/grasp_percentage', 'std_msgs/Float64')
        self.grasp_percentage_subscriber.subscribe(self.grasp_percentage_callback)

        self.gamepad_subscriber = roslibpy.Topic(self.ros_client, '/gamepad', 'sensor_msgs/Joy')
        self.gamepad_subscriber.subscribe(self.gamepad_callback)

        self.franka_pose_subscriber = roslibpy.Topic(self.ros_client, '/franka/pose', 'std_msgs/Float64MultiArray')
        self.franka_pose_subscriber.subscribe(self.franka_pose_callback)

        self.ur_tcp_pose_subscriber = roslibpy.Topic(self.ros_client, '/ur/tcp_pose', 'std_msgs/Float64MultiArray')
        self.ur_tcp_pose_subscriber.subscribe(self.ur_tcp_pose_callback)

        self.franka_pose_demand_subscriber = roslibpy.Topic(self.ros_client, '/franka/pose_demand', 'std_msgs/Float64MultiArray')
        self.franka_pose_demand_subscriber.subscribe(self.franka_pose_demand_callback)

        if self.ros_client.is_connected:
            print("Connected to rosbridge server")
        else:
            print("Cannot connect to rosbridge server")
            sys.exit()

        self.grasp_percentage = None
        self.hand_transform = None
        self.gamepad_Rec = None
        self.gamepad_L1 = False
        self.gamepad_R2 = False
    
    def create_saving_folder(self):
        self.saving_dir = "/home/robo/AdaptHand_traj/"
        self.folder_path = self.saving_dir + time.strftime("%Y%m%d-%H%M%S") + "/"
        os.makedirs(self.folder_path, exist_ok=True)
        self.saving_cam_1 = self.folder_path + "cam_1/" 
        self.saving_thirdPerson_path = self.folder_path + "cam_thridPerson/"
        os.makedirs(self.saving_cam_1, exist_ok=True)
        os.makedirs(self.saving_thirdPerson_path, exist_ok=True)
        self.saving_csv_path = self.folder_path + "trajectories.csv"
        # Check if the file exists and if it is empty
        if not os.path.isfile(self.saving_csv_path) or os.path.getsize(self.saving_csv_path) == 0:
        # Write headers to the file
            with open(self.saving_csv_path, "w") as file:
                file.write(
                        "record_t,step_id, \
                        grasping_period, \
                        franka_pose_1, franka_pose_2, franka_pose_3, franka_pose_4, franka_pose_5, franka_pose_6, franka_pose_7, \
                        ur_tcp_pose_1, ur_tcp_pose_2, ur_tcp_pose_3, ur_tcp_pose_4, ur_tcp_pose_5, ur_tcp_pose_6, \
                        franka_pose_demand_1, franka_pose_demand_2, franka_pose_demand_3, franka_pose_demand_4, franka_pose_demand_5, franka_pose_demand_6, franka_pose_demand_7,\
                        hand_demand_1, hand_demand_2, hand_demand_3, hand_demand_4, hand_demand_5, hand_demand_6,\
                        hand_pos_1, hand_pos_2, hand_pos_3, hand_pos_4, hand_pos_5, hand_pos_6,  \
                        hand_demand_raw_1, hand_demand_raw_2, hand_demand_raw_3, hand_demand_raw_4, hand_demand_raw_5, hand_demand_raw_6,\
                        hand_pos_raw_1, hand_pos_raw_2, hand_pos_raw_3, hand_pos_raw_4, hand_pos_raw_5, hand_pos_raw_6,\
                        \n"
                        )

    def grasp_percentage_callback(self, msg):
        self.grasp_percentage = msg

    def franka_pose_demand_callback(self, msg):
        self.franka_pose_demand = msg

    def franka_pose_callback(self, msg):
        self.franka_pose = msg

    def ur_tcp_pose_callback(self, msg):
        self.ur_tcp_pose = msg
        
    def gamepad_callback(self, gamepad_raw_msg:Joy):
        self.gamepad_raw_msg = gamepad_raw_msg
        # self.gamepad_L2 = gamepad_raw_msg["buttons"][11] # [11] L2, [4] upper arrow
        self.gamepad_Rec = gamepad_raw_msg["buttons"][6] # right arrow
        self.gamepad_left = gamepad_raw_msg["buttons"][7] # left arrow
        self.gamepad_L1 = gamepad_raw_msg["buttons"][10] # L1
        self.gamepad_R2 = gamepad_raw_msg["buttons"][9] # R2
        # print ("gamepad_raw_msg['buttons'] ", gamepad_raw_msg["buttons"])

SCALE_FACTOR_dict = {
    "Thumb_TIP_r_1": 9.0, # 8 to pinky
    "Thumb_TIP_r_2": 14.0,
    "Index_TIP_r_1": 10.0, # to thumb
    "Index_TIP_r_2": 8.0,
    "Pinky_TIP_r_1": 19.0,
    "Pinky_TIP_r_2": 13.0, # to thumb
}




if __name__ == "__main__":
    bridge = Bridge_record()
    cam_pi = Receive_cameras()

    vision_pro = AVP(ip="192.168.0.100")
    gripper_real = DynamixelController(dxl_ids=[1, 2, 3, 4, 5, 6])

    teleop_fingers = Teleoperator(vision_pro, None, gripper_real, real_robot=True, sim_robot=False)
    teleop_fingers.initialize()
    finger_init_demand = [0.0] * 6
    finger_current_action_demand = [0.0] * 6 
    

    thirdPersonCamera = True

    if thirdPersonCamera:
        # set up the primary camera
        camera_id = 0
        set_manual_exposure(camera_id)
        set_camera(camera_id)
        cap = cv2.VideoCapture(camera_id)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        # clear the buffer
        for i in range(10):
            ret, frame = cap.read()
            # set_manual_exposure_wrist(camera_wrist_id)
    
    step_id = 0
    time.sleep(1)

    Rec_start_time = None
    Rec_was_released = True
    gamepad_Rec_pressed_threshold = 1
    enable_record = False

    Left_start_time = None  
    Left_was_released = True
    gamepad_left_pressed_threshold = 0.5
    record_grasp = False

    while bridge.gamepad_Rec is None:
        print(" wait for gamepad")
        time.sleep(0.1)
    
    while True:
        # teleoperation soft fingers
        new_action_demand = teleop_fingers.get_action_from_avp()
 

        if bridge.gamepad_L1: # teleop_active
            finger_current_action_demand = new_action_demand
        elif bridge.gamepad_R2:
            finger_current_action_demand = finger_init_demand
        finger_norm_dem, finger_norm_pos, finger_raw_dem, finger_raw_pos = teleop_fingers.step(finger_current_action_demand)

        # Press Rec for more than 1 second to start recording, and press again to stop recording
        if bridge.gamepad_Rec == 1:
            if Rec_start_time is None:
                Rec_start_time = time.time()  # Start the timer
            
            Rec_elapsed_time = time.time() - Rec_start_time

            if Rec_elapsed_time >= gamepad_Rec_pressed_threshold:
                if not enable_record and Rec_was_released:
                    enable_record = True
                    cam_pi = Receive_cameras()
                    bridge.create_saving_folder()
                    record_t_start = time.time()
            
                elif enable_record and Rec_was_released:
                    enable_record = False
                    step_id = 0
                Rec_was_released = False

        else:
            Rec_start_time = None
            Rec_was_released = True

        
        # Press left button to start recording grasp
        if bridge.gamepad_left == 1:
            if Left_start_time is None:
                Left_start_time = time.time()
            
            Left_elapsed_time = time.time() - Left_start_time

            if Left_elapsed_time >= gamepad_left_pressed_threshold:
                if not record_grasp and Left_was_released:
                    record_grasp = True
                    ### init
                    record_t_start = time.time()      

                elif record_grasp and Left_was_released:
                    record_grasp = False
                    ### end recording
                        
                Left_was_released = False
        else:
            Left_start_time = None
            Left_was_released = True

        
        if not enable_record:
            #  continue
            if record_grasp:
                record_grasp = False
            print("STOP")
            time.sleep(0.05)
             
        elif enable_record and not record_grasp:
            print("Recording================================================================================================================")
            print("")
            print("")
            print("")
        
        elif enable_record and record_grasp:
            print("Recording Grasping ======================================================================================================================================")
        

        # label the grasping period and non-grasping period (arm movement)
        if record_grasp:
            grasping_period = 1.0
        else:
            grasping_period = 0.0

        if enable_record:

            t_start = time.time()

            if thirdPersonCamera:
                for _ in range(2):
                    ret, frame = cap.read()

            # print("time to read 2 frames: ", time.time() - t_start)
            # show_camera_properties(camera_id)

            path_cam1 = bridge.saving_cam_1 + "image_" + str(step_id) + ".png"
            for _ in range(2):
                frame_img_1 = cam_pi.get_images() # lower middle
            record_t = time.time() - record_t_start
        
            # save to dataset
            
            cv2.imwrite(path_cam1, frame_img_1)
            if thirdPersonCamera:
                frame_filename = bridge.saving_thirdPerson_path + "image_" + str(step_id) + ".png"
                cv2.imwrite(frame_filename, frame)

            save_pose = True
            if save_pose:
            
                franka_pose = bridge.franka_pose["data"]  # arm pose in world (AVP) coordinate framework
                ur_tcp_pose = bridge.ur_tcp_pose["data"]  # arm pose in arm coordinate framework
                
                franka_pose_demand = bridge.franka_pose_demand["data"]
                hand_demand = finger_current_action_demand
                hand_pos = finger_norm_pos
                hand_demand_raw = finger_raw_dem
                hand_pos_raw = finger_raw_pos

                # Write  record_t and step_id to file with headers
                with open(bridge.saving_csv_path, "a") as file:
                    file.write(f"{record_t},{step_id},\
                               {grasping_period},\
                                {franka_pose[0]},{franka_pose[1]},{franka_pose[2]},{franka_pose[3]},{franka_pose[4]},{franka_pose[5]},{franka_pose[6]},\
                                {ur_tcp_pose[0]}, {ur_tcp_pose[1]}, {ur_tcp_pose[2]}, {ur_tcp_pose[3]}, {ur_tcp_pose[4]}, {ur_tcp_pose[5]}, \
                                {franka_pose_demand[0]},{franka_pose_demand[1]},{franka_pose_demand[2]},{franka_pose_demand[3]},{franka_pose_demand[4]},{franka_pose_demand[5]},{franka_pose_demand[6]},\
                                {hand_demand[0]},{hand_demand[1]},{hand_demand[2]},{hand_demand[3]},{hand_demand[4]},{hand_demand[5]},\
                                {hand_pos[0]},{hand_pos[1]},{hand_pos[2]},{hand_pos[3]},{hand_pos[4]},{hand_pos[5]},\
                                {hand_demand_raw[0]},{hand_demand_raw[1]},{hand_demand_raw[2]},{hand_demand_raw[3]},{hand_demand_raw[4]},{hand_demand_raw[5]},\
                                {hand_pos_raw[0]},{hand_pos_raw[1]},{hand_pos_raw[2]},{hand_pos_raw[3]},{hand_pos_raw[4]},{hand_pos_raw[5]},\
                                \n")
                
                # {hand_demand_cvt[0]},{hand_demand_cvt[1]},{hand_demand_cvt[2]},{hand_demand_cvt[3]},{hand_demand_cvt[4]},{hand_demand_cvt[5]},{hand_demand_cvt[6]},{hand_demand_cvt[7]},{hand_demand_cvt[8]},{hand_demand_cvt[9]},{hand_demand_cvt[10]},{hand_demand_cvt[11]},{hand_demand_cvt[12]},\
                # print("time to write to file: ", time.time() - t_start)
            time_gap = 0.2
            if time_gap - (time.time() - t_start) > 0:
                time.sleep(time_gap - (time.time() - t_start))
                # print("Time to read 10 frames: ", time.time() - t_start)
            else:
                print("Not enought !!! Time to read 10 frames: ", time.time() - t_start)
            step_id += 1


 
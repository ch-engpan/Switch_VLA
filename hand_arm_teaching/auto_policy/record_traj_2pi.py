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
from camera_pi_receiver import Receive_cameras
from copy import deepcopy as cp
from knob_reader import Knob
from adapt_hand_driver.hand_regulator import HandRegulator

class Bridge_record:

    def __init__(self) -> None:

        self.ros_client = roslibpy.Ros(host='localhost', port=9090)
        self.ros_client.run()

        self.gp = GamepadFunctions()
        self.hand_regulator = HandRegulator()

        # Subscribers
        self.grasp_percentage_subscriber = roslibpy.Topic(self.ros_client, '/grasp_percentage', 'std_msgs/Float64')
        self.grasp_percentage_subscriber.subscribe(self.grasp_percentage_callback)

        self.hand_pose_subscriber = roslibpy.Topic(self.ros_client, '/hand_transform', 'geometry_msgs/PoseStamped')
        self.hand_pose_subscriber.subscribe(self.hand_transform_callback)

        self.gamepad_subscriber = roslibpy.Topic(self.ros_client, '/gamepad', 'sensor_msgs/Joy')
        self.gamepad_subscriber.subscribe(self.gamepad_callback)

        self.franka_pose_subscriber = roslibpy.Topic(self.ros_client, '/franka/pose', 'std_msgs/Float64MultiArray')
        self.franka_pose_subscriber.subscribe(self.franka_pose_callback)


        self.ur_tcp_pose_subscriber = roslibpy.Topic(self.ros_client, '/ur/tcp_pose', 'std_msgs/Float64MultiArray')
        self.ur_tcp_pose_subscriber.subscribe(self.ur_tcp_pose_callback)

        self.hand_wrist_servo_subscriber = roslibpy.Topic(self.ros_client, '/adapt_1/current_servo_data', 'sensor_msgs/JointState')
        self.hand_wrist_servo_subscriber.subscribe(self.hand_wrist_servo_callback)
        self.target_hand_servo_names = ['Thumb_CMC2', 'Thumb_CMC1', 'Index_MCP', 'Middle_MCP', 'Ring_MCP', 'Pinky_MCP', 'Pinky_PIP_DIP', 'Ring_PIP_DIP', 'Middle_PIP_DIP', 'Index_PIP_DIP', 'Thumb_MCP', 'Thumb_IP', 'Finger_MCP_Spread']
        
        self.target_wrist_servo_names = ['Wrist_Thumb_Side', 'Wrist_Pinky_Side']
        self.target_wrist_joint_demand_names = ['Wrist_Pitch', 'Wrist_Yaw']


        # /adapt_1/est_joint_states
        self.hand_wrist_est_joint_states_subscriber = roslibpy.Topic(self.ros_client, '/adapt_1/est_joint_states', 'sensor_msgs/JointState')
        self.hand_wrist_est_joint_states_subscriber.subscribe(self.hand_wrist_est_joint_states_callback)
        self.hand_joint_state_names = ['Thumb_CMC2', 'Thumb_CMC1', 'Index_MCP', 'Middle_MCP', 'Ring_MCP', 'Pinky_MCP',
                                      'Pinky_PIP', 'Pinky_DIP', 'Ring_PIP', 'Ring_DIP', 'Middle_PIP', 
                                      'Middle_DIP', 'Index_PIP', 'Index_DIP', 'Thumb_MCP', 'Thumb_IP',
                                      'Index_MCP_Spread', 'Middle_MCP_Spread', 'Ring_MCP_Spread', 
                                      'Pinky_MCP_Spread', 'Wrist_Pitch', 'Wrist_Yaw']

        # demand data
        # self.hand_demand_subscriber = roslibpy.Topic(self.ros_client, '/adapt_1/servo_demand_cvt', 'sensor_msgs/JointState')
        # self.hand_demand_subscriber.subscribe(self.hand_servo_demand_callback)
        
        # /adapt_1/hand/joint_demand
        self.hand_joint_demand_subscriber = roslibpy.Topic(self.ros_client, '/adapt_1/hand/joint_demand', 'sensor_msgs/JointState')
        self.hand_joint_demand_subscriber.subscribe(self.hand_joint_demand_callback)

        self.wrist_demand_subscriber = roslibpy.Topic(self.ros_client, '/adapt_1/wrist/joint_demand', 'sensor_msgs/JointState')
        self.wrist_demand_subscriber.subscribe(self.wrist_joint_demand_callback)

        self.franka_pose_demand_subscriber = roslibpy.Topic(self.ros_client, '/franka/pose_demand', 'std_msgs/Float64MultiArray')
        self.franka_pose_demand_subscriber.subscribe(self.franka_pose_demand_callback)


        self.hand_spring_subscriber = roslibpy.Topic(self.ros_client, '/adapt_1/sensing/spring/treated', 'sensor_msgs/JointState')
        self.hand_spring_subscriber.subscribe(self.hand_spring_callback)
        self.target_hand_spring_names = ["Thumb_CMC1", "Thumb_CMC2", "Index_MCP", "Middle_MCP", "Ring_MCP", "Pinky_MCP"]
        
        # self.wrist_demand_subscriber = roslibpy.Topic(self.ros_client, '/wrist/servo_demand', 'std_msgs/Float64MultiArray')
        # self.wrist_demand_subscriber.subscribe(self.wrist_demand_callback)

        # #/hand_wrist/servo_positions
        # self.hand_wrist_pose_subscriber = roslibpy.Topic(self.ros_client, '/hand_wrist/servo_positions', 'std_msgs/Float64MultiArray')
        # self.hand_wrist_pose_subscriber.subscribe(self.hand_wrist_pose_callback)
        

        if self.ros_client.is_connected:
            print("Connected to rosbridge server")
        else:
            print("Cannot connect to rosbridge server")
            sys.exit()

        self.grasp_percentage = None
        self.hand_transform = None
        self.gamepad_Rec = None
    
    def create_saving_folder(self):

        self.saving_dir = "/home/robo/AdaptHand_traj/"
        self.folder_path = self.saving_dir + time.strftime("%Y%m%d-%H%M%S") + "/"
        os.makedirs(self.folder_path, exist_ok=True)
        self.saving_cam_1 = self.folder_path + "cam_1/" 
        self.saving_cam_2 = self.folder_path + "cam_2/" 
        self.saving_cam_3 = self.folder_path + "cam_3/"
        self.saving_thirdPerson_path = self.folder_path + "cam_thridPerson/"
        os.makedirs(self.saving_cam_1, exist_ok=True)
        os.makedirs(self.saving_cam_2, exist_ok=True)
        os.makedirs(self.saving_cam_3, exist_ok=True)
        os.makedirs(self.saving_thirdPerson_path, exist_ok=True)
        self.saving_csv_path = self.folder_path + "trajectories.csv"
            # Check if the file exists and if it is empty
        if not os.path.isfile(self.saving_csv_path) or os.path.getsize(self.saving_csv_path) == 0:
        # Write headers to the file
            with open(self.saving_csv_path, "w") as file:
                file.write(
                       "record_t,step_id, pos_x_hand_transform, pos_y, pos_z, ori_x, ori_y, ori_z, ori_w, grasp_percentage,\
                        grasping_period, \
                        franka_pose_1, franka_pose_2, franka_pose_3, franka_pose_4, franka_pose_5, franka_pose_6, franka_pose_7, \
                        ur_tcp_pose_1, ur_tcp_pose_2, ur_tcp_pose_3, ur_tcp_pose_4, ur_tcp_pose_5, ur_tcp_pose_6, \
                        hand_pos_1, hand_pos_2, hand_pos_3, hand_pos_4, hand_pos_5, hand_pos_6, hand_pos_7, hand_pos_8, hand_pos_9, hand_pos_10, hand_pos_11, hand_pos_12, hand_pos_13, \
                        wrist_pos_1, wrist_pos_2, \
                        hand_vel_1, hand_vel_2, hand_vel_3, hand_vel_4, hand_vel_5, hand_vel_6, hand_vel_7, hand_vel_8, hand_vel_9, hand_vel_10, hand_vel_11, hand_vel_12, hand_vel_13, \
                        wrist_vel_1, wrist_vel_2, \
                        hand_eff_1, hand_eff_2, hand_eff_3, hand_eff_4, hand_eff_5, hand_eff_6, hand_eff_7, hand_eff_8, hand_eff_9, hand_eff_10, hand_eff_11, hand_eff_12, hand_eff_13, \
                        wrist_eff_1, wrist_eff_2, \
                        spring_Thumb_CMC1, spring_Thumb_CMC2, spring_Index_MCP, spring_Middle_MCP, spring_Ring_MCP, spring_Pinky_MCP,\
                        knob_angle, \
                        franka_pose_demand_1, franka_pose_demand_2, franka_pose_demand_3, franka_pose_demand_4, franka_pose_demand_5, franka_pose_demand_6, franka_pose_demand_7,\
                        hand_demand_pos_1, hand_demand_pos_2, hand_demand_pos_3, hand_demand_pos_4, hand_demand_pos_5, hand_demand_pos_6, hand_demand_pos_7, hand_demand_pos_8, hand_demand_pos_9, hand_demand_pos_10, hand_demand_pos_11, hand_demand_pos_12, hand_demand_pos_13,\
                        wrist_demand_pos_1, wrist_demand_pos_2,\
                            \n"
                        #  hand_demand_pos_cvt_1, hand_demand_pos_cvt_2, hand_demand_pos_cvt_3, hand_demand_pos_cvt_4, hand_demand_pos_cvt_5, hand_demand_pos_cvt_6, hand_demand_pos_cvt_7, hand_demand_pos_cvt_8, hand_demand_pos_cvt_9, hand_demand_pos_cvt_10, hand_demand_pos_cvt_11, hand_demand_pos_cvt_12, hand_demand_pos_cvt_13,\
                        )


    def grasp_percentage_callback(self, msg):
        self.grasp_percentage = msg

    def hand_transform_callback(self, msg):
        self.hand_transform = msg

    
    def hand_joint_demand_callback(self, msg):
        # hand_joint_state_names
        joint_dict = dict(zip(list(msg["name"]), list(msg["position"])))  ## MAYbe have to record
        servo_pos = self.hand_regulator.hand_pos_to_servo_pos(joint_dict)

        self.servo_demand_cvt_data = [ servo_pos[target_name] for target_name in self.target_hand_servo_names ]
        self.hand_demand_pos = self.servo_demand_cvt_data
        # for i in range(len(self.target_hand_servo_names)):
        #     print(f"{self.target_hand_servo_names[i]}: {self.servo_demand_cvt_data[i]}             {self.servo_demand_cvt_data[i] - self.hand_demand_pos[i]}")
        #     print(f"{self.hand_demand_pos[i] }: {self.hand_demand_pos[i]}")
        
        # print("")
        # print("received hand joint command")
    
    # def hand_servo_demand_callback(self, msg):
    #     self.hand_demand_pos_cvt = [0.0] * len(self.target_hand_servo_names)
    #     for idx, target_name in enumerate(self.target_hand_servo_names):
    #         self.hand_demand_pos_cvt[idx] = msg["position"][msg["name"].index(target_name)]
        # print("received cvt")
    
    def wrist_joint_demand_callback(self, msg):
        self.wrist_demand_pos = [0.0] * len(self.target_wrist_joint_demand_names)
        for idx, target_name in enumerate(self.target_wrist_joint_demand_names):
            self.wrist_demand_pos[idx] = msg["position"][msg["name"].index(target_name)]
    
    def hand_wrist_est_joint_states_callback(self, msg):
        self.hand_est_pose = [0.0] * len(self.hand_joint_state_names)
        for idx, target_name in enumerate(self.hand_joint_state_names):
            self.hand_est_pose[idx] = msg["position"][msg["name"].index(target_name)]
            
    
    def hand_wrist_servo_callback(self, msg):
        # self.hand_demand = msg 
        # print("Received hand demand:")
        # print("Joint Names:", msg['name'])
        # print("Positions:", msg['position'])
        # print("Velocities:", msg['velocity'])
        # print("Efforts:", msg['effort'])
        len_hand = len(self.target_hand_servo_names)
        len_wrist = len(self.target_wrist_servo_names)
        self.hand_pos = [0.0] * len_hand; self.wrist_pos = [0.0] * len_wrist; 
        self.hand_vel = [0.0] * len_hand; self.wrist_vel = [0.0] * len_wrist; 
        self.hand_eff = [0.0] * len_hand; self.wrist_eff = [0.0] * len_wrist
        
        # for name, pos, vel, eff in zip(msg["name"], msg["position"], msg["velocity"], msg["effort"]):
        #     for target_name in self.target_hand_servo_names:
        #         if name == target_name:
        #             idx = self.target_hand_servo_names.index(name)
        #             self.hand_pos[idx] = pos
        #             self.hand_vel[idx] = vel
        #             self.hand_eff[idx] = eff

        #     for target_name in self.target_wrist_servo_names:
        #         if name == target_name:
        #             idx = self.target_wrist_servo_names.index(name)
        #             self.wrist_pos[idx] = pos
        #             self.wrist_vel[idx] = vel
        #             self.wrist_eff[idx] = eff
        # self.wrist_vel_cp = cp(self.wrist_vel)
        # self.wrist_vel = [0.0] * len_wrist
        
        for idx, target_name in enumerate(self.target_hand_servo_names):
                self.hand_pos[idx] = msg["position"][msg["name"].index(target_name)]
                self.hand_vel[idx] = msg["velocity"][msg["name"].index(target_name)]
                self.hand_eff[idx] = msg["effort"][msg["name"].index(target_name)]

        for idx, target_name in enumerate(self.target_wrist_servo_names):
                self.wrist_pos[idx] = msg["position"][msg["name"].index(target_name)]
                self.wrist_vel[idx] = msg["velocity"][msg["name"].index(target_name)]
                self.wrist_eff[idx] = msg["effort"][msg["name"].index(target_name)]

        # # check if self.hand_servo_positions equals to self.hand_pos
        # for idx in range(len(self.target_wrist_servo_names)):
        #     if self.wrist_vel_cp[idx]!= self.wrist_vel[idx]:
        #         print("hand_pos and hand_servo_positions are equal")
                


        # self.hand_pos = msg["position"][:13]
        # self.wrist_pos = msg["position"][13:]
        # self.hand_vel = msg["velocity"][:13]
        # self.wrist_vel = msg["velocity"][13:]
        # self.hand_eff = msg["effort"][:13]
        # self.wrist_eff = msg["effort"][13:]
        """
            Received hand demand:
            Joint Names: ['Thumb_CMC2', 'Thumb_CMC1', 'Index_MCP', 'Middle_MCP', 'Ring_MCP', 'Pinky_MCP', 'Pinky_PIP_DIP', 'Ring_PIP_DIP', 'Middle_PIP_DIP', 'Index_PIP_DIP', 'Thumb_MCP', 'Thumb_IP', 'Finger_MCP_Spread', 'Wrist_Thumb_Side', 'Wrist_Pinky_Side']
            Positions: [104.486087, 59.126655, 13.911532999999991, 4.487622000000016, 3.739588999999995, 3.9700630000000103, 2.2475530000000106, 1.5014390000000049, 0.18499299999999153, -0.08251799999999321, 6.946843000000001, -0.3032049999999913, 15.410094, 23.619075000000002, 13.138553000000002]
            Velocities: [1.3739999999999999, 1.3739999999999999, 1.3739999999999999, 1.3739999999999999, 1.3739999999999999, 0.0, -0.0, -1.3739999999999999, -0.0, -0.0, -0.0, -1.3739999999999999, 1.3739999999999999, -0.0, 1.3739999999999999]
            Efforts: [0.0, 10.76, 0.0, 10.76, 0.0, 0.0, 0.0, 10.76, 0.0, 0.0, 0.0, -21.52, -26.9, 134.5, -102.22]
        """
        
    
    def hand_spring_callback(self, msg):
        self.spring_pos = [0.0] * len(self.target_hand_spring_names)
        for idx, target_name in enumerate(self.target_hand_spring_names):
            self.spring_pos[idx] = msg["position"][msg["name"].index(target_name)]

    def franka_pose_demand_callback(self, msg):
        self.franka_pose_demand = msg

    def franka_pose_callback(self, msg):
        self.franka_pose = msg


    def ur_tcp_pose_callback(self, msg):
        self.ur_tcp_pose = msg
        # print("ur_tcp_pose ", self.ur_tcp_pose)
        # print("ur_tcp_pose ", len(self.ur_tcp_pose["data"]))
        
    
    def gamepad_callback(self, gamepad_raw_msg:Joy):
        self.gamepad_raw_msg = gamepad_raw_msg
        # self.gamepad_L2 = gamepad_raw_msg["buttons"][11] # [11] L2, [4] upper arrow
        self.gamepad_Rec = gamepad_raw_msg["buttons"][6] # right arrow
        self.gamepad_left = gamepad_raw_msg["buttons"][7] # left arrow
        # print ("gamepad_raw_msg['buttons'] ", gamepad_raw_msg["buttons"])
        # self.gp.convert_joy_msg_to_dictionary(gamepad_raw_msg)

if __name__ == "__main__":

    thirdPersonCamera = True
    knob_task = False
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

    if knob_task:
        knob = Knob(port = "/dev/ttyACM0", baudrate = 115200)
    
    bridge = Bridge_record()

    cam_pi = Receive_cameras()
    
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

        # Press Rec for more than 1 second to start recording, and press again to stop recording
        if bridge.gamepad_Rec == 1:
            if Rec_start_time is None:
                Rec_start_time = time.time()  # Start the timer
            
            Rec_elapsed_time = time.time() - Rec_start_time

            if Rec_elapsed_time >= gamepad_Rec_pressed_threshold:
                if not enable_record and Rec_was_released:
                    enable_record = True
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

        
        # print(knob.angle)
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
           
        # elif not enable_record and record_grasp:
        #     print("wrong combination")
        #     exit()
        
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
            path_cam2 = bridge.saving_cam_2 + "image_" + str(step_id) + ".png"
            path_cam3 = bridge.saving_cam_3 + "image_" + str(step_id) + ".png"

            frame_img_1 = cam_pi.img2 # upper
            frame_img_2 = cam_pi.img1 # lower middle
            frame_img_3 = cam_pi.img3

            frame_img_1 = cv2.rotate(frame_img_1, cv2.ROTATE_180)
            frame_img_2 = cv2.rotate(frame_img_2, cv2.ROTATE_180)

            record_t = time.time() - record_t_start
            
            # save to dataset
            cv2.imwrite(path_cam1, frame_img_1)
            cv2.imwrite(path_cam2, frame_img_2)
            cv2.imwrite(path_cam3, frame_img_3)
            if thirdPersonCamera:
                frame_filename = bridge.saving_thirdPerson_path + "image_" + str(step_id) + ".png"
                cv2.imwrite(frame_filename, frame)

            # overwrite and save the last frame
            cv2.imwrite("image_" + str(0) + ".png", frame_img_1)
            cv2.imwrite("image_" + str(1) + ".png", frame_img_2)
            cv2.imwrite("image_" + str(2) + ".png", frame_img_3)
            if thirdPersonCamera:
                cv2.imwrite("image_" + str(3) + ".png", frame)

            # print("time to save frame: ", time.time() - t_start)

            save_pose = True
            if save_pose:
            
                pos_x = bridge.hand_transform["pose"]["position"]["x"]
                pos_y = bridge.hand_transform["pose"]["position"]["y"]
                pos_z = bridge.hand_transform["pose"]["position"]["z"]
                ori_x = bridge.hand_transform["pose"]["orientation"]["x"]
                ori_y = bridge.hand_transform["pose"]["orientation"]["y"]
                ori_z = bridge.hand_transform["pose"]["orientation"]["z"]
                ori_w = bridge.hand_transform["pose"]["orientation"]["w"]
                grasp_percentage = bridge.grasp_percentage["data"]

                franka_pose = bridge.franka_pose["data"]  # arm pose in world (AVP) coordinate framework
                ur_tcp_pose = bridge.ur_tcp_pose["data"]  # arm pose in arm coordinate framework

                hand_pos, wrist_pos = bridge.hand_pos, bridge.wrist_pos
                hand_vel, wrist_vel = bridge.hand_vel, bridge.wrist_vel
                hand_eff, wrist_eff = bridge.hand_eff, bridge.wrist_eff
                spring_pos = bridge.spring_pos
                if knob_task:
                    knob_angle = knob.angle
                else:
                    knob_angle = -1 # dummy value

                franka_pose_demand = bridge.franka_pose_demand["data"]
                hand_demand_pos = bridge.hand_demand_pos
                # hand_demand_pos_cvt = bridge.hand_demand_pos_cvt
                wrist_demand_pos = bridge.wrist_demand_pos
                # print("franka_pose_demand ", franka_pose_demand)
                # print("hand_demand_pos ", hand_demand_pos)
                # print("wrist_demand_pos ", wrist_demand_pos)



                # print("time to read all data: ", time.time() - t_start)


                # Write  record_t and step_id to file with headers
                with open(bridge.saving_csv_path, "a") as file:
                    file.write(f"{record_t},{step_id},{pos_x},{pos_y},{pos_z},{ori_x},{ori_y},{ori_z},{ori_w},{grasp_percentage},\
                               {grasping_period},\
                                {franka_pose[0]},{franka_pose[1]},{franka_pose[2]},{franka_pose[3]},{franka_pose[4]},{franka_pose[5]},{franka_pose[6]},\
                                 {ur_tcp_pose[0]}, {ur_tcp_pose[1]}, {ur_tcp_pose[2]}, {ur_tcp_pose[3]}, {ur_tcp_pose[4]}, {ur_tcp_pose[5]}, \
                               {hand_pos[0]},{hand_pos[1]},{hand_pos[2]},{hand_pos[3]},{hand_pos[4]},{hand_pos[5]},{hand_pos[6]},{hand_pos[7]},{hand_pos[8]},{hand_pos[9]},{hand_pos[10]},{hand_pos[11]},{hand_pos[12]},\
                                {wrist_pos[0]},{wrist_pos[1]},\
                               {hand_vel[0]},{hand_vel[1]},{hand_vel[2]},{hand_vel[3]},{hand_vel[4]},{hand_vel[5]},{hand_vel[6]},{hand_vel[7]},{hand_vel[8]},{hand_vel[9]},{hand_vel[10]},{hand_vel[11]},{hand_vel[12]},\
                                {wrist_vel[0]},{wrist_vel[1]},\
                                {hand_eff[0]},{hand_eff[1]},{hand_eff[2]},{hand_eff[3]},{hand_eff[4]},{hand_eff[5]},{hand_eff[6]},{hand_eff[7]},{hand_eff[8]},{hand_eff[9]},{hand_eff[10]},{hand_eff[11]},{hand_eff[12]},\
                                {wrist_eff[0]},{wrist_eff[1]},\
                                {spring_pos[0]},{spring_pos[1]},{spring_pos[2]},{spring_pos[3]},{spring_pos[4]},{spring_pos[5]}, \
                                {knob_angle}, \
                                {franka_pose_demand[0]},{franka_pose_demand[1]},{franka_pose_demand[2]},{franka_pose_demand[3]},{franka_pose_demand[4]},{franka_pose_demand[5]},{franka_pose_demand[6]},\
                                {hand_demand_pos[0]},{hand_demand_pos[1]},{hand_demand_pos[2]},{hand_demand_pos[3]},{hand_demand_pos[4]},{hand_demand_pos[5]},{hand_demand_pos[6]},{hand_demand_pos[7]},{hand_demand_pos[8]},{hand_demand_pos[9]},{hand_demand_pos[10]},{hand_demand_pos[11]},{hand_demand_pos[12]},\
                                {wrist_demand_pos[0]},{wrist_demand_pos[1]}, \
                                \n")
                    # {hand_demand_pos_cvt[0]},{hand_demand_pos_cvt[1]},{hand_demand_pos_cvt[2]},{hand_demand_pos_cvt[3]},{hand_demand_pos_cvt[4]},{hand_demand_pos_cvt[5]},{hand_demand_pos_cvt[6]},{hand_demand_pos_cvt[7]},{hand_demand_pos_cvt[8]},{hand_demand_pos_cvt[9]},{hand_demand_pos_cvt[10]},{hand_demand_pos_cvt[11]},{hand_demand_pos_cvt[12]},\
                # print("time to write to file: ", time.time() - t_start)
            time_gap = 0.2
            if time_gap - (time.time() - t_start) > 0:
                time.sleep(time_gap - (time.time() - t_start))
                # print("Time to read 10 frames: ", time.time() - t_start)
            else:
                print("Not enought !!! Time to read 10 frames: ", time.time() - t_start)
            step_id += 1

    
    # if bridge.hand_transform is not None and bridge.grasp_percentage is not None:
    #     print("bridge.hand_transform['pose'] ", bridge.hand_transform["pose"])
    #     print("grasp_percentage ", bridge.grasp_percentage)

"""bridge.hand_transform['pose']  {'position': {'x': 0.6640674218807854, 'y': 0.24455691598659804, 'z': 0.15895901885796387}, 'orientation': {'x': -0.05939220111257632, 'y': 0.547730941425045, 'z': 0.7817709233581592, 'w': -0.29205753824266945}}
grasp_percentage  {'data': -0.0}



                file.write(
                       "record_t,step_id, pos_x, pos_y, pos_z, ori_x, ori_y, ori_z, ori_w, grasp_percentage,\
                        grasping_period, \
                        franka_pose_1, franka_pose_2, franka_pose_3, franka_pose_4, franka_pose_5, franka_pose_6, franka_pose_7, \
                        ur_tcp_pose_1, ur_tcp_pose_2, ur_tcp_pose_3, ur_tcp_pose_4, ur_tcp_pose_5, ur_tcp_pose_6, \
                        hand_pos_1, hand_pos_2, hand_pos_3, hand_pos_4, hand_pos_5, hand_pos_6, hand_pos_7, hand_pos_8, hand_pos_9, hand_pos_10, hand_pos_11, hand_pos_12, hand_pos_13, \
                        wrist_pos_1, wrist_pos_2, \
                        hand_vel_1, hand_vel_2, hand_vel_3, hand_vel_4, hand_vel_5, hand_vel_6, hand_vel_7, hand_vel_8, hand_vel_9, hand_vel_10, hand_vel_11, hand_vel_12, hand_vel_13, \
                        wrist_vel_1, wrist_vel_2, \
                        hand_eff_1, hand_eff_2, hand_eff_3, hand_eff_4, hand_eff_5, hand_eff_6, hand_eff_7, hand_eff_8, hand_eff_9, hand_eff_10, hand_eff_11, hand_eff_12, hand_eff_13, \
                        wrist_eff_1, wrist_eff_2, \n"
                        )


"""



 
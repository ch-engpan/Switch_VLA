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
# from rclpy.node import Node
from adapt_hand_driver.hand_regulator import HandRegulator




# from vla_inference import openVLA_hand
from diff_inference import diffusion_hand
from camera_pi_receiver import Receive_cameras
from vla_inference_pi import pi_VLA


def quat_to_euler(_quat_df):
    # print(f'Quat: {quat_df}')
    rot = Rotation.from_quat(_quat_df)

    _rot_euler = rot.as_euler('xyz', degrees=True)
    # print(f'Rot euler: {rot_euler}')
    return _rot_euler

def euler_to_quat(euler_df):
    rot = Rotation.from_euler('xyz', euler_df, degrees=True)
    rot_quat = rot.as_quat()
    # Rotation.from_euler('xyz', rot_euler, degrees=True).as_quat()
    return rot_quat

class Bridge_control:

    def __init__(self) -> None:

        self.ros_client = roslibpy.Ros(host='localhost', port=9090)
        self.ros_client.run()

        self.gp = GamepadFunctions()
        self.hand_regulator = HandRegulator()


        # # Publishers -----------------------------------------
        self.hand_servo_publisher = roslibpy.Topic(self.ros_client, '/grasp_percentage', 'std_msgs/Float64')
        self.hand_servo_publisher.advertise()

        self.hand_transform_pose_publisher = roslibpy.Topic(self.ros_client, '/wrist/demand', 'std_msgs/Float64MultiArray')
        self.hand_transform_pose_publisher.advertise()
        
        self.hand_servo_mt_publisher = roslibpy.Topic(self.ros_client, '/adapt_1/hand/servo_demand', 'sensor_msgs/JointState') # '/hand/servo_demand'
        self.hand_servo_mt_publisher.advertise()
        

        self.franka_pose_publisher = roslibpy.Topic(self.ros_client, '/franka/pose_demand', 'std_msgs/Float64MultiArray')
        self.franka_pose_publisher.advertise()



      # wrist - 2 deg
        self.target_wrist_joint_names = ['Wrist_Pitch', 'Wrist_Yaw']
        self.wrist_joint_publisher = roslibpy.Topic(self.ros_client, '/adapt_1/wrist/joint_demand', 'sensor_msgs/JointState')
        self.wrist_joint_publisher.advertise()

        self.ur_tcp_pose_publisher = roslibpy.Topic(self.ros_client, '/ur/tcp_pose_demand', 'std_msgs/Float64MultiArray')
        self.ur_tcp_pose_publisher.advertise()


        # New topic for local control
        self.local_control_publisher = roslibpy.Topic(self.ros_client, '/local_control', 'std_msgs/Bool')
        self.local_control_publisher.advertise()


        # Subscribers -----------------------------------------
        self.gamepad_subscriber = roslibpy.Topic(self.ros_client, '/gamepad', 'sensor_msgs/Joy')
        self.gamepad_subscriber.subscribe(self.gamepad_callback)

        self.hand_pose_subscriber = roslibpy.Topic(self.ros_client, '/hand_transform', 'std_msgs/Float64MultiArray')
        self.hand_pose_subscriber.subscribe(self.hand_pose_callback)

        # self.grasp_percentage_subscriber = roslibpy.Topic(self.ros_client, '/grasp_percentage', 'std_msgs/Float64')
        # self.grasp_percentage_subscriber.subscribe(self.grasp_percentage_callback)

        # subscribe /hand_wrist/servo_positions -  read hand 13 dof + wrist 2 dof
        self.hand_wrist_servo_subscriber = roslibpy.Topic(self.ros_client, '/adapt_1/current_servo_data', 'sensor_msgs/JointState')
        self.hand_wrist_servo_subscriber.subscribe(self.hand_wrist_servo_callback)

        self.target_hand_servo_names = ['Thumb_CMC2', 'Thumb_CMC1', 'Index_MCP', 'Middle_MCP', 'Ring_MCP', 'Pinky_MCP', 'Pinky_PIP_DIP', 'Ring_PIP_DIP', 'Middle_PIP_DIP', 'Index_PIP_DIP', 'Thumb_MCP', 'Thumb_IP', 'Finger_MCP_Spread']
        self.target_wrist_servo_names = ['Wrist_Thumb_Side', 'Wrist_Pinky_Side']


        self.hand_spring_subscriber = roslibpy.Topic(self.ros_client, '/adapt_1/sensing/spring/treated', 'sensor_msgs/JointState')
        self.hand_spring_subscriber.subscribe(self.hand_spring_callback)
        self.target_hand_spring_names = ["Thumb_CMC1", "Thumb_CMC2", "Index_MCP", "Middle_MCP", "Ring_MCP", "Pinky_MCP"]
        
        

        self.franka_pose_subscriber = roslibpy.Topic(self.ros_client, '/franka/pose', 'std_msgs/Float64MultiArray')
        self.franka_pose_subscriber.subscribe(self.franka_pose_callback)

        self.ur_tcp_pose_subscriber = roslibpy.Topic(self.ros_client, '/ur/tcp_pose', 'std_msgs/Float64MultiArray')
        self.ur_tcp_pose_subscriber.subscribe(self.ur_tcp_pose_callback)
        
        self.grasp_p = 0
        self.gamepad_L1 = None
        self.gp_R2_pressed = False
        self.franka_pose = None
        self.hand_transform = None

        self.grasp_percentage = 0




    # Publisher Functions -----------------------------------------
    def publish_local_control(self, control_state): # Function to publish a value to local_control
        self.local_control_publisher.publish(Message({'data': control_state}))


    def publish_hand_grasp_percentage(self, position):
        # Create a message
        message = roslibpy.Message({'data': position})
        self.hand_servo_publisher.publish(message)
        print(f'Published hand grasp percentage: {position}')


    def publish_hand_servo_mt(self, mt_demands, init=False):
        # convert to numpy.float64
        mt_demands = np.array(mt_demands, dtype=np.float64)
        # Create a message  
        message = roslibpy.Message({
            "header": {"stamp": { "sec": 0,"nsec": 0 },"frame_id": ""},
            "name":list(self.target_hand_servo_names) ,
            "position":list(mt_demands) # must be list and float64
            })

        self.hand_servo_mt_publisher.publish(message)


        # print(f'Published hand mt demands: {mt_demands}')
        # print(f'Published hand mt demands: {len(mt_demands)}')
        # print("datatype: ", type(list(mt_demands)))
        # print("datatype list(mt_demands)[0]: ", type(list(mt_demands)[0]))
        
    def publish_wrist_joint_mt(self, mt_wrist_demands, init=False):
       # convert to numpy.float64
        mt_wrist_demands = np.array(mt_wrist_demands, dtype=np.float64)
        # Create a message
        message = roslibpy.Message({
            "header": {"stamp": { "sec": 0,"nsec": 0 },"frame_id": ""},
            "name": list(self.target_wrist_joint_names),
            "position": list(mt_wrist_demands) # must be list and float64
            })
        self.wrist_joint_publisher.publish(message)

    def publish_hand_transform_pose(self, pose):
        # Create a message
        pose = np.array(pose, dtype=np.float64)
        message = roslibpy.Message({'data': pose.tolist()})
        self.hand_transform_pose_publisher.publish(message)
        # print(f'Published Franka pose: {pose}')
    
    def publish_franka_pose(self, pose):
        # convert to numpy.float64
        pose = np.array(pose, dtype=np.float64)
        pose = pose.tolist() 
        # Create a message
        message = roslibpy.Message({'data': pose})
        self.franka_pose_publisher.publish(message)

    def publish_ur_tcp_pose(self, pose):
        # Create a message
        pose = np.array(pose, dtype=np.float64)
        message = roslibpy.Message({'data': pose.tolist()})
        self.ur_tcp_pose_publisher.publish(message)
        # print(f'Published UR TCP pose: {pose}')



    # Subscriber Functions -----------------------------------------
    def hand_pose_callback(self, msg):
        # self.hand_percentage = msg
        self.hand_transform  = msg
        # print(f'Hand pose: {msg}')

    # def grasp_percentage_callback(self, msg):
    #     self.grasp_percentage = msg
    
    def hand_wrist_servo_callback(self, msg):
        # self.hand_servo_pos = msg["data"][:13]
        # self.wrist_servo_positions = msg["data"][13:]

        self.hand_servo_pos = [0.0] * len(self.target_hand_servo_names) 
        self.wrist_servo_pos = [0.0] * len(self.target_wrist_servo_names)
        # for name, pos in zip(msg["name"], msg["position"]):
        #     for target_name in self.target_hand_servo_names:
        #         if name == target_name:
        #             idx = self.target_hand_servo_names.index(name)
        #             self.hand_servo_pos[idx] = pos

        for idx, target_name in enumerate(self.target_hand_servo_names):
            self.hand_servo_pos[idx] = msg["position"][msg["name"].index(target_name)]
        
        for idx, target_name in enumerate(self.target_wrist_servo_names):
            self.wrist_servo_pos[idx] = msg["position"][msg["name"].index(target_name)]

        pitch, yaw  = self.hand_regulator.wrist_servo_pos_to_pitch_yaw(self.wrist_servo_pos[0], self.wrist_servo_pos[1])
        self.wrist_joint_pos = [pitch, yaw]



    def hand_spring_callback(self, msg):
        
        self.spring_pos = [0.0] * len(self.target_hand_spring_names)
        # for name, pos, in zip(msg["name"], msg["position"],):
        #     for target_name in target_hand_spring_names:
        #         if name == target_name:
        #             idx = target_hand_spring_names.index(name)
        #             self.spring_pos[idx] = pos

        for idx, target_name in enumerate(self.target_hand_spring_names):
            self.spring_pos[idx] = msg["position"][msg["name"].index(target_name)]
            # print(f'{target_name}: {self.spring_pos[idx]}')
    
    def franka_pose_callback(self, msg):
        # self.franka_pose = msg["data"]
        self.franka_pose = msg
     
    def ur_tcp_pose_callback(self, msg):
        self.ur_tcp_pose = msg

    def gamepad_callback(self, gamepad_raw_msg:Joy):
        self.gamepad_raw_msg = gamepad_raw_msg
        # print(f'Gamepad: {gamepad_raw_msg}')
        self.gamepad_L1 = gamepad_raw_msg["buttons"][10]
        self.gamepad_L2 = gamepad_raw_msg["buttons"][11]
        self.gamepad_left = gamepad_raw_msg["buttons"][7]
        self.gamepad_R2 = gamepad_raw_msg["buttons"][9]



    def hand_back_init(self,):
        if self.gp.button_data["L1"] != 1:
        ####################
        # if True:
            if self.gamepad_R2 == 1:
                if self.gp_R2_pressed == False:
                    self.gp_R2_pressed = True
                    self.R2_t = time.time()
                else:
                    if time.time() - self.R2_t > 1 :
                        # raw_demand = cp(self.current_servo_position)
                        # print("self.raw[:6]", self.raw[:6])
                        # self.backinit_step += 1
                        
                        # print("Resetting arm to initial pose  percentage ", self.backinit_step/self.backinit_steps)
                        # print("Resetting arm to initial pose  percentage ", self.backinit_step)
                        self.publish_hand_servo_mt([0]*13)
                        self.publish_wrist_joint_mt([0, 0])
            else:
                self.gp_R2_pressed = False
                self.backinit_step = 0
        ######################

        

class DiffuController():
    def __init__(self, diffModel_label, command_type):
        diffModel_label_splits = diffModel_label.split("_")
        self.command_type = command_type

        if "randomCrop" in diffModel_label:
            imgCrop = True
        else:
            imgCrop = False
        
        if "imgNorm" in diffModel_label:
            imgNorm = True
        else:
            imgNorm = False
        
        if "a_pos" in diffModel_label:
            action_mode = "pos"
        else:
            action_mode = "vel"
        self.action_mode = action_mode

        if "imgState+wrist" in diffModel_label:
            imgState = "wrist"
        else:
            imgState = "wristThird"
        
        if "preDone" in diffModel_label:
            preDone = True
        else:
            preDone = False
        if "spring" in diffModel_label:
            use_spring = True
        else:
            use_spring = False
        if "grey" in diffModel_label or "gray" in diffModel_label:
            imgGrey = True
        else:
            imgGrey = False
        self.imgGrey = imgGrey
        
        self.cam_list =[]
        for i in range(1, 4):
            if (f"cam_{i}" in diffModel_label) or (f"cam{i}" in diffModel_label):
                self.cam_list.append("cam_" + str(i))
        if ("cam_thridPerson" in diffModel_label) or ("camthridPerson" in diffModel_label) :
            self.cam_list.append("cam_thridPerson")
        print(f'cam_list: {self.cam_list}')

        self.preDone = preDone
        print(f'action_mode: {action_mode}')
        print(f'imgCrop: {imgCrop}')
        print(f'imgNorm: {imgNorm}')
        print(f'imgState: {imgState}')

        if "mtDemands" in diffModel_label or "grasp+mtDemands" in diffModel_label:
            grasp_mode = "mtDemands"
        else:
            grasp_mode = "percentage"
        print(f'grasp_mode: {grasp_mode}')

        if "eulerAg" in diffModel_label:
            use_eulerAg = True
        else:
            use_eulerAg = False
        print(f'use_eulerAg: {use_eulerAg}')
        self.use_eulerAg = use_eulerAg  
        
        self.grasp_mode = grasp_mode
        self.use_spring = use_spring

        self.last_handwrist_demand = None

        diffModel_root_dir = "/home/robo/Projects/p7_vla/trained_diffusion_models/"
        diffModel_dir = diffModel_root_dir + diffModel_label + "/"
        
        if ema_use:
            model_path = diffModel_dir +  "ema_diffusion_model_epoch_800.pth"
        else:
            model_path = diffModel_dir +  "diffusion_model_epoch_800.pth"

        stats_path = diffModel_dir  + "stats.npz"

        self.diffusion_model = diffusion_hand(
                                            model_path, stats_path, 
                                            imgCrop = imgCrop, imgNorm = imgNorm, grasp_mode = grasp_mode, imgState = imgState, preDone = preDone, use_eulerAg = use_eulerAg,
                                            use_spring = use_spring,
                                            cam_list = self.cam_list,
                                            command_type = self.command_type
                                            )
        

    def get_obs(self, frame_dict, bridge):
        save_traj = False
        if save_traj:
            root_dir = "/home/robo/Projects/p7_vla/diffu_autonomous/"
            time_str = time.strftime("%Y%m%d-%H%M%S") 
            image_path = root_dir + "robot_going_diff_"+ time_str + ".png"
            image_path_wrist = root_dir + "robot_going_diff_wrist_"+ time_str + ".png"
        else:
            image_path = "robot_going_diff"
        

        def read_image(img, key):
            # img = []
            # with Image.open(image_path + "_" + key + ".png") as img:
            #     # print(f'Original size: {img.size}')  # Original size: (640, 480)
            #     # convert to RGB
            #     img = cv2.imread(image_path + "_" + key + ".png")

            if not self.imgGrey:
                img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                resized_img = cv2.resize(img, (320, 240))
            else:   
                img_gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
                resized_img_gray = cv2.resize(img_gray, (320, 240)) 
                resized_img = np.stack([resized_img_gray]*3, axis=-1) # Stack the grayscale image into 3 channels to match RGB shape
                print("Gray image")
            # return resized_img
            return np.asarray(resized_img, dtype=np.uint8)
        
        
        resized_img_dic = {}
        for key in frame_dict.keys():
            cv2.imwrite(image_path + "_" + key + ".png", frame_dict[key])
            resized_img_dic[key] = read_image(frame_dict[key], key)

        
        # Get proprio from Robot
        while bridge.franka_pose is None:
            print(" wait for franka_pose")
            time.sleep(0.1)
        while bridge.hand_transform is None:
            print(" wait for hand_transform")
            time.sleep(0.1)

        pos_x = float(bridge.franka_pose["data"][0])
        pos_y = float(bridge.franka_pose["data"][1])
        pos_z = float(bridge.franka_pose["data"][2])
        ori_x = float(bridge.franka_pose["data"][3])
        ori_y = float(bridge.franka_pose["data"][4])
        ori_z = float(bridge.franka_pose["data"][5])
        ori_w = float(bridge.franka_pose["data"][6])

        # Inference
        t_pred = time.time()
        # def predict(self, image: Image.Image, proprio=None, num_diffusion_iters = 16):
        if self.use_eulerAg:
            state_quaternion = [ori_x, ori_y, ori_z, ori_w]
            state_euler = quat_to_euler(state_quaternion)
            state_arm = [pos_x, pos_y, pos_z, state_euler[0], state_euler[1], state_euler[2]]
        else:
            quat = [ori_x, ori_y, ori_z, ori_w]
            if quat[-1] < 0: # if the quaternion is negative, flip it
                quat = [-quat[0], -quat[1], -quat[2], -quat[3]]
            state_arm = [pos_x, pos_y, pos_z, quat[0], quat[1], quat[2], quat[3]]
        
        if self.grasp_mode == "percentage":
            proprio = state_arm + [bridge.grasp_p]  # percentage
        elif self.grasp_mode == "mtDemands":
            if self.command_type == "hand_wrist_demands":
                proprio = state_arm + bridge.hand_servo_pos + bridge.wrist_joint_pos  # 13 dof mt commands + wrist 2 dof
            else:
                proprio = state_arm + bridge.hand_servo_pos  # 13 dof mt commands

        
        if self.use_spring:
            proprio += bridge.spring_pos

        # if self.grasp_mode == "percentage":
        #     proprio = [pos_x, pos_y, pos_z, ori_x, ori_y, ori_z, ori_w, bridge.grasp_p] # percentage
        # elif self.grasp_mode == "mtDemands":
        #     proprio = [pos_x, pos_y, pos_z, ori_x, ori_y, ori_z, ori_w ] + bridge.hand_servo_pos # 13 dof mt commands
        
        # print("[pos_x, pos_y, pos_z, ori_x, ori_y, ori_z, ori_w ] ", [pos_x, pos_y, pos_z, ori_x, ori_y, ori_z, ori_w ]     )
        # print(f"proprio:  {proprio}")
        # print(f"proprio:  {len(proprio)}")

        return resized_img_dic, proprio, t_pred
        


    def diff_control(self, frame_dict, bridge,):
        time_iter = time.time()

        resized_img_dic, proprio, t_pred = self.get_obs(frame_dict, bridge)
        
        self.diffusion_model.update_obs_horizon(resized_img_dic, proprio)

        time_infer = time.time()
        action_seq = self.diffusion_model.predict(
                                    image_dic = resized_img_dic,
                                    proprio = proprio,
                                    num_diffusion_iters = 100  # 16
                                    )
        # time.sleep(0.05)
        print(f"Diffu Time to infer: {time.time() - time_infer}")
        print(f"Diffu Time to predict: {time.time() - time_iter}")
        
    
        return action_seq, proprio
        



class VLAController():
    def __init__(self, model_label):
        self.model_label = model_label

        # self.vla_model = openVLA_hand(model_version=model_label)
        self.vla_model = pi_VLA(model_path=model_label)

        # detect if combImg is in the model name
        if "combImg" in model_label:
            self.img_combine_switch = True
        else:
            self.img_combine_switch = False

        if "img256" in model_label:
            self.img_size = 256
            self.wrist_img_size = 100
        else:
            self.img_size = 224
            self.wrist_img_size = 80

        if "armTCP" in model_label:
            self.armTCP = True
        else:
            self.armTCP = False
        
        print("")
        print(f"VLA Image combine switch: {self.img_combine_switch}")
        print(f"self.armTCP: {self.armTCP}")
        print(f"VLA Image size: {self.img_size},  wrist image size: {self.wrist_img_size}")
        print("")

        self.pred_count = 0             # prediction times
        self.vla_placing_moves = 0
        self.second_diff_loaded = False
        


    def vla_predict(self, frame, frame_wrist, language_prompt, proprio_vla):
        time_iter = time.time()
        

        # save the image
        image_path = "robot_going_vla.png"
        cv2.imwrite(image_path, frame)
        image_path_wrist = "robot_going_vla_wrist.png"
        cv2.imwrite(image_path_wrist, frame_wrist)
        time.sleep(0.1)

        use_cv2 = False

        if not use_cv2:
            with Image.open(image_path) as img:
                img = img.convert('RGB')
                img = np.asarray(img, dtype=np.uint8)
            with Image.open(image_path_wrist) as img_wrist:
                img_wrist = img_wrist.convert('RGB')
                img_wrist = np.asarray(img_wrist, dtype=np.uint8)


        elif use_cv2:
            # print(f'Original size: {img.size}')  # Original size: (640, 480)
            # convert to RGB
            img = cv2.imread(image_path)
            img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            
            img_wrist = cv2.imread(image_path_wrist)
            img_wrist = cv2.cvtColor(img_wrist, cv2.COLOR_BGR2RGB)
  

        if self.img_combine_switch:
            resized_img = cv2.resize(img, (self.img_size, self.img_size - self.wrist_img_size))
            resized_img_wrist = cv2.resize(img_wrist, (self.img_size, self.wrist_img_size))
            resized_img_wrist = cv2.flip(resized_img_wrist, 0)
            resized_img_wrist = cv2.flip(resized_img_wrist, 1)

            combined_image = np.vstack((resized_img, resized_img_wrist))
            img_camera = combined_image

            combined_image_save = cv2.cvtColor(combined_image, cv2.COLOR_RGB2BGR)
            cv2.imwrite("robot_combined_image.png", combined_image_save)
            
        else:
            img_camera = cv2.resize(img, (self.img_size, self.img_size))
        
        # # convert to PIL image
        # img_camera = np.asarray(img_camera, dtype=np.uint8) # TO Check !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
        # img_camera = Image.fromarray(img_camera)


        # Inference
        t_pred = time.time()
        vla_action = self.vla_model.prediction(image=frame, wrist_image=frame_wrist, INSTRUCTION=language_prompt, proprio=proprio_vla)
        vla_action = vla_action[:20, :] # only take the first 20 actions
        
        print("proprio_vla: ", proprio_vla)
        print("vla_action: ", vla_action)
        if self.pred_count == 0  :
            input("Press Enter to continue...")
        
        
        print(f"VLA Time to predict: {time.time() - t_pred}")

        print(f'VLA Action: {vla_action.shape} ')


        # print("")
        print("VLA Time Loop: ", time.time() - time_iter)
        print("")

  
        self.pred_count += 1

        return vla_action
    
    def get_handtransform_proprio(self, bridge):
        # Get proprio from Robot
        pos_x = float(bridge.hand_transform["data"][0])
        pos_y = float(bridge.hand_transform["data"][1])
        pos_z = float(bridge.hand_transform["data"][2])
        ori_x = float(bridge.hand_transform["data"][3])
        ori_y = float(bridge.hand_transform["data"][4])
        ori_z = float(bridge.hand_transform["data"][5])
        ori_w = float(bridge.hand_transform["data"][6])

        quat = [ori_x, ori_y, ori_z, ori_w]
        rot_euler = quat_to_euler(quat)
        return [pos_x, pos_y, pos_z, rot_euler[0], rot_euler[1], rot_euler[2] ]
    

    def get_franka_proprio(self, bridge):
        pos_x = float(bridge.franka_pose["data"][0])
        pos_y = float(bridge.franka_pose["data"][1])
        pos_z = float(bridge.franka_pose["data"][2])
        ori_x = float(bridge.franka_pose["data"][3])
        ori_y = float(bridge.franka_pose["data"][4])
        ori_z = float(bridge.franka_pose["data"][5])
        ori_w = float(bridge.franka_pose["data"][6])
        state_quaternion = [ori_x, ori_y, ori_z, ori_w]
        state_euler = quat_to_euler(state_quaternion)

        return [pos_x, pos_y, pos_z, state_euler[0], state_euler[1], state_euler[2]]
    
        

class ControllerSwitch():
    EVENT_THRESHOLD = 0.8
    REQUIRED_CONSECUTIVE_INFERENCES = 3

    def __init__(self):

        self.t_vla2diff = 0 
        self.t_dff2vla = 0

        self.model = "diffu"  # "vla" or "diffu"
        self.event_count = 0

        # self.hand_hold = False
        # self.hand_release = False

    def update_event_count(self, event_signal):
        if event_signal > self.EVENT_THRESHOLD:
            self.event_count += 1
        else:
            self.event_count = 0

    @property
    def event_ready(self):
        return self.event_count >= self.REQUIRED_CONSECUTIVE_INFERENCES

class recording_traj():
    def __init__(self):
        self.recording = False
        self.recording_traj = []
        self.recording_traj_wrist = []
        self.recording_traj_grasp = []
        
    def create_saving_folder(self):

        self.saving_dir = "/home/robo/Projects/p7_vla/recorded_traj_autonomous/"
        self.folder_path = self.saving_dir + time.strftime("%Y%m%d-%H%M%S") + "/"
        os.makedirs(self.folder_path, exist_ok=True)
        # self.saving_images_path = self.folder_path + "images/" 
        # self.saving_wrist_images_path = self.folder_path + "images_wrist/" 
        # os.makedirs(self.saving_images_path, exist_ok=True)
        # os.makedirs(self.saving_wrist_images_path, exist_ok=True)
        self.saving_csv_path = self.folder_path + "trajectories.csv"
            # Check if the file exists and if it is empty
        if not os.path.isfile(self.saving_csv_path) or os.path.getsize(self.saving_csv_path) == 0:
        # Write headers to the file
            with open(self.saving_csv_path, "w") as file:
                file.write("record_t,step_id, pos_x, pos_y, pos_z, ori_x, ori_y, ori_z, ori_w, \
                           fr_pose_x, fr_pose_y, fr_pose_z, fr_pose_ori_x, fr_pose_ori_y, fr_pose_ori_z, fr_pose_ori_w, \
                           grasp_percentage, \
                           hand_demand_1, hand_demand_2, hand_demand_3, hand_demand_4, hand_demand_5, hand_demand_6, hand_demand_7, hand_demand_8, hand_demand_9, hand_demand_10, hand_demand_11, hand_demand_12, hand_demand_13, \
                           hand_wrist_1, hand_wrist_2, \
                           diff_action_done, \
                           arm_tcp_pose_1, arm_tcp_pose_2, arm_tcp_pose_3, arm_tcp_pose_4, arm_tcp_pose_5, arm_tcp_pose_6, \
                           control_mode,\
                           spring_Thumb_CMC1, spring_Thumb_CMC2, spring_Index_MCP, spring_Middle_MCP, spring_Ring_MCP, spring_Pinky_MCP, \
                           knob_angle, \
                           \n")

        self.saving_diffu_action_done_path = self.folder_path + "_diffu_action_done.csv"
        with open(self.saving_diffu_action_done_path, "w") as file:
            file.write("record_t,step_id, diff_action_done, vla_action_done \n")
    
    def rename_saving_folder(self, task_score):
        new_folder_name = self.folder_path.rstrip("/") + f"_score-{task_score}/"
        os.rename(self.folder_path, new_folder_name)
        print(f"Renamed folder to: {new_folder_name}")
        self.folder_path = new_folder_name


def deactivate_hand_transform_control(bridge):
    # Deactivate hand_transform control
    print("Deactivating hand_transform control")
    pose_demand = [0 for _ in range(8)]
    pose_demand [-2] = 1
    pose_demand [-1] = -1 # deactivate hand_transform control
    bridge.publish_hand_transform_pose(pose_demand)

# pose_demand = [0 for _ in range(8)]
#                 pose_demand [-2] = 1
#                 pose_demand [-1] = -1 # deactivate hand_transform control
#                 bridge.publish_hand_transform_pose(pose_demand)

if __name__ == "__main__":

    thirdPersonCamera = True
    if thirdPersonCamera:
        # set up the primary camera   
        camera_id = 0
        set_manual_exposure(camera_id)
        set_camera(camera_id)
        cap = cv2.VideoCapture(camera_id)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        
        # # set up the wrist camera
        # camera_wrist_id = 4
        # set_manual_exposure_wrist(camera_wrist_id)
        # set_camera_wrist(camera_wrist_id)
        # cap_wrist = cv2.VideoCapture(camera_wrist_id)
        # cap_wrist.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        for i in range(10):
            ret, frame = cap.read()
            # set_manual_exposure_wrist(camera_wrist_id)
            # ret, frame_wrist = cap_wrist.read()
            # set_manual_exposure_wrist(camera_wrist_id)

    cam_pi = Receive_cameras()

    bridge = Bridge_control()

    record_traj = True
    # record_traj = False
    if record_traj:
        record_class = recording_traj()
        record_class.create_saving_folder()
        step_id = 0
    

    """
    /franka/pose_demand array('d', [0.3124760961201518, 0.2756004564258191, 0.43746970942599483, 0.6326948230050335, -0.5646823019895475, 0.05786932817758129, -0.5267658869162753])
    L1 pressed   pose  [0.3124760961201518, 0.2756004564258191, 0.43746970942599483, -1.512501804962809, 1.3499130543430256, -0.13834072942917144]

    /franka/pose_demand array('d', [0.42723309139010646, 0.2685930665737781, 0.4068033414571725, 0.6311905933832216, -0.5635794961377617, 0.041139618151102134, -0.5313041672865223])
    L1 pressed   pose  [0.42723309139010646, 0.2685930665737781, 0.4068033414571725, -1.505976030707472, 1.344660743488553, -0.09815621382431208]

    """
    


# ================================  VLA MODEL ================================
   
    vla_folder = "openvla-7b+adapthand_dataset+b22+lr-2e-05+lora-r32+dropout-0.0--v6_9-12_Pepper_tape_paper_combImg_armMoveOnly_armTCP_crr_all--160000_chkpt-acc-099"
 
    
    if vla_folder[-1] != "/":
        vla_folder += "/"

    # Language prompt
    language_instruction_list = [

    "Put Red Pepper on Purple Plate",
    "Put Red Pepper on Yellow Plate",

    "Put Tape on Purple Plate",
    "Put Tape on Yellow Plate",

    "Put Blue Paper on Purple Plate",
    "Put Blue Paper on Yellow Plate",

    "Put Banana on Purple Plate",
    "Put Orange on Purple Plate",
] 
    
    # vla_folder = "/home/robo/Projects/p7_vla/pi_0/pi_0_code/openpi/checkpoints/pi0_myDataset/my_experiment_postit_bottle2_use/20000"

    vla_folder = "/home/robo/Projects/p7_vla/pi_0/pi_0_code/openpi/checkpoints/pi0_myDataset/my_experiment_nov2/20000"
    


    language_instruction_list = [
                                "open the bottle lid", 
                                "grab the bottle and pour water into the cup",
                                "take a postit note", 
                                "stick the postit note on the blue box",
                                # "grasp one bottle",
                                "grasp two bottles",
                                "put into the bin",
                                
                                    ]



    

    
# ================================  DIFFUSION MODEL ================================


    diffModel_label =     "Demo_2025-10-11---postit_pick_diff_postitpick+imgState_cam1_cam2_cam3_camthridPerson+arm_6dof+a_pos_eulerAg+grasp_mtDemands+b64_onlyGrasp_4cams_preDone_randomCrop_imgNormobsH_2-2_lr_1e-4_wd_1e-6_servo_s_demand_a_2025-10-11_22-06-57",

    diffModel_label_2 = "Demo_2025-10-11---postit_paste_move_diff_postitpick+imgState_cam1_cam2_cam3_camthridPerson+arm_6dof+a_pos_eulerAg+grasp_mtDemands+b64_onlyGrasp_4cams_preDone_randomCrop_imgNormobsH_2-2_lr_1e-4_wd_1e-6_servo_s_demand_a_2025-10-12_05-30-15",


    
    # diffModel_label = "Demo_2025_11-25_multi_grasp---multi_grasp2_train+imgState_cam1_cam2_cam3_camthridPerson+arm_6dof+a_pos_eulerAg+grasp_mtDemands+b64_onlyGrasp_4cams_preDone_randomCrop_imgNormobsH_2-2_lr_1e-4_wd_1e-6_servo_s_demand_a_2025-12-03_02-51-53"


    ema_use = True
    ema_use = False


    command_type_list = ["hand_wrist_demands",  "hand_transform",]
    command_type = command_type_list[0]  # can be "hand_wrist_demands", "hand_transform"

    knob_task = False
    if knob_task:
        knob = Knob(port = "/dev/ttyACM0", baudrate = 115200)
        time.sleep(1)



    t_load = time.time()
    Diffu_Crtl = DiffuController(diffModel_label, command_type)
    print(" load diff time ", time.time() - t_load)


    Ctrl_Switch = ControllerSwitch()
    time.sleep(1)

    Ctrl_Switch.model = "diffu"

    time.sleep(1)
    debug_mode = True  



    debug_mode = False
    t_load = time.time()
    VLA_Crtl = VLAController(vla_folder)
    print(" load vla time ", time.time() - t_load)
    Ctrl_Switch.model = "vla"


    record_t_start = time.time()
    while bridge.gamepad_L1 is None:
        print(" wait for gamepad")
        time.sleep(0.1)

    pause_via_input = False



# ================================  MAIN LOOP ================================


    time_start = time.time()    
    diffModel_label_old = "None"
    while time.time() - time_start < 2000:

        # print("franka_pose", bridge.hand_transform["data"] )
              
        # ori_x = float(bridge.hand_transform["data"][3])
        # ori_y = float(bridge.hand_transform["data"][4])
        # ori_z = float(bridge.hand_transform["data"][5])
        # ori_w = float(bridge.hand_transform["data"][6])

        # print(f'ori_x: {ori_x}, ori_y: {ori_y}, ori_z: {ori_z}, ori_w: {ori_w}')
        # print("====================================================================================================")

        # Decide when to switch between models -----------------------------------------
        if not debug_mode:
            if Ctrl_Switch.model == "vla" and Ctrl_Switch.t_vla2diff == 0 and Ctrl_Switch.event_ready:
                Ctrl_Switch.t_vla2diff += 1
                Ctrl_Switch.model = "diffu"
                Ctrl_Switch.event_count = 0
                print("Switching to Diffusion Model")
                time.sleep(0.1)
            
                if pause_via_input:
                    input("Press Enter to continue... ")
                time.sleep(0.1)

                tcp_pose_demand[-1] = -1
                bridge.publish_ur_tcp_pose(tcp_pose_demand) # -1 to fully deactivate the TCP control,

                deactivate_hand_transform_control(bridge)



            elif Ctrl_Switch.model == "diffu" and Ctrl_Switch.t_dff2vla == 0 and Ctrl_Switch.event_ready:
                Ctrl_Switch.t_dff2vla += 1
                Ctrl_Switch.model = "vla"
                print("Switching BACK to VLA Model")
                Ctrl_Switch.event_count = 0
                time.sleep(0.1)

                # tcp_pose_demand[-1] = 0
                # bridge.publish_ur_tcp_pose(tcp_pose_demand) # 0 get good orientation for vla

                print("Lifted the arm and closed the hand")
                if pause_via_input:
                    input("Press Enter to continue... ")
                time.sleep(0.1)

            # self.t_vla2diff = 0 
            # self.t_dff2vla = 0
            elif Ctrl_Switch.t_vla2diff == 1 and Ctrl_Switch.t_dff2vla == 1 and Ctrl_Switch.event_ready:
                Ctrl_Switch.event_count = 0
                
                task_score = str(input("task success or not? Press Enter a score, 0000 or 1000 or 1010 or 1100 or 1110 or 0011 or 1100 or 1111 ...  "))

                # rename the folder self.folder_path - add task score
                if record_traj:
                    record_class.rename_saving_folder(str(task_score))
                input("Press Enter to continue... ")

                while True:
                    time.sleep(0.1)
                    print("You can now safely bring the robot to rest position")
                    bridge.hand_back_init()


                for j in range(5):
                    ori_x = float(bridge.hand_transform["data"][3])
                    ori_y = float(bridge.hand_transform["data"][4])
                    ori_z = float(bridge.hand_transform["data"][5])
                    ori_w = float(bridge.hand_transform["data"][6])

                    pose_demand  = []
                    # knob
                    # pose_demand.append(0.00)
                    # pose_demand.append(-0.02)
                    # pose_demand.append(0.0)

                    # postit good
                    # pose_demand.append(-0.02)
                    # pose_demand.append(0.02)
                    # pose_demand.append(0.02)

                    pose_demand.append(-0.02)
                    pose_demand.append(0.015)
                    pose_demand.append(0.03)


                    pose_demand.append(ori_x)
                    pose_demand.append(ori_y)
                    pose_demand.append(ori_z)
                    pose_demand.append(ori_w)
                    pose_demand.append( 1.0) # 1 for vel velocity control
                    bridge.publish_hand_transform_pose(pose_demand)

                    grasp_percentage = 1.0
                    bridge.publish_hand_grasp_percentage(grasp_percentage)
                    time.sleep(0.1)

                Ctrl_Switch.t_vla2diff += 1
                print("Lifted the arm ")
                if pause_via_input:
                    input("vla switch again to diffu, press enter to continue... ")

                Ctrl_Switch.model = "diffu"
            
            elif Ctrl_Switch.t_vla2diff == 2 and Ctrl_Switch.t_dff2vla == 1 and Ctrl_Switch.event_ready:
                Ctrl_Switch.event_count = 0
                print("Finished both VLA and Diffusion tasks, stopping the control loop.")
                print ("Ctrl_Switch.t_vla2diff ", Ctrl_Switch.t_vla2diff)
                print ("Ctrl_Switch.t_dff2vla ", Ctrl_Switch.t_dff2vla)
                task_score = str(input("task success or not? Press Enter a score, 00 or 01 or 10 or 11 ...  "))

                # rename the folder self.folder_path - add task score
                if record_traj:
                    record_class.rename_saving_folder(str(task_score))

                input("Press Enter to continue... ")
                while True:
                    time.sleep(0.1)
                    print("You can now safely bring the robot to rest position")
                    bridge.hand_back_init()
                


            print("")
            print(f"    ===================================================    Model    ======================================   : {Ctrl_Switch.model}")
            print("")

        # Capture a image from the camera -----------------------------------------
        def get_camera_frame(cap, cam_pi, thirdPersonCamera=False):
            if thirdPersonCamera:
                for i in range(2):
                    ret, frame = cap.read()
                    # set_manual_exposure_wrist(camera_wrist_id)
                    # ret, frame_wrist = cap_wrist.read()
                    # set_manual_exposure_wrist(camera_wrist_id)
    
            frame_img_1, frame_img_2, frame_img_3 = cam_pi.get_images()

            if thirdPersonCamera:
                frame_dict = {"cam_1": frame_img_1, "cam_2": frame_img_2, "cam_3": frame_img_3, "cam_thridPerson": frame}
            else:
                frame_dict = {"cam_1": frame_img_1, "cam_2": frame_img_2, "cam_3": frame_img_3}
            return frame_dict
        
        # Capture a image from the camera -----------------------------------------
        frame_dict = get_camera_frame(cap, cam_pi, thirdPersonCamera=thirdPersonCamera)
            
        # Control the robot ----------------------------------------- VLA -------------------------
        if Ctrl_Switch.model == "vla":
            deactivate_hand_transform_control(bridge)
            if VLA_Crtl.pred_count % 100 == 0:

                user_input = input("Please enter a number     (0 for 'open the bottle lid', 1 for 'grab the bottle and pour water into the cup', 2 for 'take a postit note', 3 for 'stick the postit note on the blue box', \
                                   4 for 'grasp two bottles', 5 for 'put into the bin'): ")
                
                language_idx = int(user_input)
                VLA_Crtl.pred_count = 0
                # record_t_start = time.time()

                if diffModel_label_old != diffModel_label:
                    t_load = time.time()
                    Diffu_Crtl = DiffuController(diffModel_label, command_type)
                    print(" load diff time ", time.time() - t_load)
                    diffModel_label_old = diffModel_label
            
            if Ctrl_Switch.t_vla2diff == 1 and Ctrl_Switch.t_dff2vla == 1 and VLA_Crtl.second_diff_loaded == False:
                # user_input = input("Please enter a number     (0 for open the bottle lid, 1 for grab the bottle and pour water into the cup, 2 for take a postit note, 3 for stick the postit note on the blue box): ")
                # language_idx = int(user_input)
                language_idx += 1
                print(f"Switching to next language instruction index: {language_idx}")
                # -----------------------------------------

                VLA_Crtl.second_diff_loaded = True

            language_prompt = language_instruction_list[language_idx]

            bridge.publish_local_control(False)
            # vla control
            frame = frame_dict["cam_thridPerson"]
            frame_wrist = frame_dict["cam_1"]  # use cam_1 as wrist camera
            # proprio_vla = VLA_Crtl.get_handtransform_proprio(bridge)
            proprio_vla = VLA_Crtl.get_franka_proprio(bridge)

            proprio_vla.append(bridge.grasp_percentage) # add grasp percentage to proprio

            vla_action_chunk = VLA_Crtl.vla_predict(frame, frame_wrist, language_prompt, proprio_vla=proprio_vla)
            event_signal = vla_action_chunk[-1, -1]
            bridge.grasp_percentage = event_signal
            # Count the final action's event score once for this inference.
            Ctrl_Switch.update_event_count(event_signal)

            for i in range(len(vla_action_chunk)):

                vla_action = list(vla_action_chunk[i])


                grasp_percentage = vla_action[-1]

                if record_traj:
                        with open(record_class.saving_diffu_action_done_path, "a") as file:
                            file.write(f"{time.time() - record_t_start}, {step_id}, {-1}, {grasp_percentage} \n")

                if Ctrl_Switch.event_ready and Ctrl_Switch.t_vla2diff == 1 and Ctrl_Switch.t_dff2vla == 1: # release motion
                    
                    print("Event count ", Ctrl_Switch.event_count)
                    # input("Press Enter to continue... Now we have to release")
                    # release the hand

                    # interpolate between Diffu_Crtl.last_handwrist_demand and [0]*15
                    alpha = grasp_percentage
                    last_cmd = np.array(Diffu_Crtl.last_handwrist_demand, dtype=float)
                    init_cmd = np.zeros(15)
                    grasp_mtDemands = (1 - alpha) * last_cmd + alpha * init_cmd

                    hand_demand = grasp_mtDemands[0:13]
                    wrist_demand = grasp_mtDemands[13:15]
                    bridge.publish_hand_servo_mt(hand_demand)
                    # bridge.publish_wrist_joint_mt(wrist_demand)

                # Execute the action -------------------
                pose_demand  = []
    
                arm_tcp_pose = bridge.ur_tcp_pose["data"]

                if not VLA_Crtl.armTCP:
                    pose_demand.extend(vla_action[:3])

                    pose_euler = vla_action[3:6]
                    rot_quat = euler_to_quat(pose_euler)
                    pose_demand.extend(rot_quat[:])

                    pose_demand.append(0) # 1 for vel velocity control - for autonomous node

                    tcp_pose_demand = [arm_tcp_pose[0], 
                                    arm_tcp_pose[1], 
                                    arm_tcp_pose[2], 
                                    arm_tcp_pose[0], 
                                    arm_tcp_pose[1], 
                                    arm_tcp_pose[2], 
                                        -1]  # -1 to deactivate the TCP control, 
                    bridge.publish_ur_tcp_pose(tcp_pose_demand)

                    # bridge.publish_hand_transform_pose(pose_demand)

                    # add offset to franka pose
                    if Ctrl_Switch.t_vla2diff == 1 and Ctrl_Switch.t_dff2vla == 1:
                        offset_x = -0.035
                        offset_y = 0.035
                    else:
                        offset_x = 0.0
                        offset_y = 0.0
                    pose_demand[0] += offset_x
                    pose_demand[1] += offset_y
                    bridge.publish_franka_pose(pose_demand[:-1])
                    print("VLA move arm Franka ------------------ ", pose_demand[:-1])
                    

                    
                else:
                    pose_demand.append(arm_tcp_pose[0] + vla_action[0]*scaler)
                    pose_demand.append(arm_tcp_pose[1] + vla_action[1]*scaler)
                    pose_demand.append(arm_tcp_pose[2] + vla_action[2]*scaler)

                    # tcp_ori_x = arm_tcp_pose[3]
                    # tcp_ori_y = arm_tcp_pose[4]
                    # tcp_ori_z = arm_tcp_pose[5]
                    rot_euler = [arm_tcp_pose[3] + vla_action[3]*scaler,  arm_tcp_pose[4] + vla_action[4]*scaler,   arm_tcp_pose[5] + vla_action[5]*scaler]
                    print("VLA move arm ")
                    print("use TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP control")
                    print(f'pos: {pose_demand}')
                    print(f'rot_euler: {rot_euler}')
                    pose_demand.append(rot_euler[0])
                    pose_demand.append(rot_euler[1])
                    pose_demand.append(rot_euler[2])
                    pose_demand.append(1.0) # 1 to activate the TCP control, this signal should be pos control !!!

                    bridge.publish_ur_tcp_pose(pose_demand)

                
                print(f"Event count: {Ctrl_Switch.event_count}")
                    

                # Publish the commands from VLA
                grasp_percentage = vla_action[6]
                print(f'grasp: {grasp_percentage}')

                if Ctrl_Switch.t_vla2diff == 0:
                    grasp_percentage_pub = 0
                else:
                    grasp_percentage_pub = grasp_percentage
                
                if Ctrl_Switch.t_dff2vla == 1:
                    VLA_Crtl.vla_placing_moves += 1
                    if VLA_Crtl.vla_placing_moves <= 10: # not release in first 10 steps
                        grasp_percentage_pub = 1
                    else:
                        grasp_percentage_pub = grasp_percentage 
                        
                grasp_percentage_pub = grasp_percentage

                bridge.publish_hand_grasp_percentage(grasp_percentage_pub)
                

                # make sure enough time is given for the robot to move
                time.sleep(0.1)

        # Control the robot ----------------------------------------- DIFFUSION -------------------------
        elif Ctrl_Switch.model == "diffu":

            deactivate_hand_transform_control(bridge)

            bridge.hand_back_init()
                
            Diffu_Crtl.cam_list

            action_seq, proprio = Diffu_Crtl.diff_control(frame_dict, bridge)
            if Diffu_Crtl.preDone:
                Ctrl_Switch.update_event_count(action_seq[-1][-1])

            # Execute the action sequence -------------------

            time_action_start = time.time()
            for i in range(1, len(action_seq)):
                print(f"i   : {i}")
                # Get proprio from Robot
                pos_x = float(bridge.franka_pose["data"][0])
                pos_y = float(bridge.franka_pose["data"][1])
                pos_z = float(bridge.franka_pose["data"][2])
                ori_x = float(bridge.franka_pose["data"][3])
                ori_y = float(bridge.franka_pose["data"][4])
                ori_z = float(bridge.franka_pose["data"][5])
                ori_w = float(bridge.franka_pose["data"][6])

                if Diffu_Crtl.preDone:
                    action = action_seq[i][:-1]
                    action_done = action_seq[i][-1]
                    action_done = np.round(action_done, 2)
                    print(f"Diffu action_done: =========================   {action_done}  =========================== ")
                    if record_traj:
                        with open(record_class.saving_diffu_action_done_path, "a") as file:
                            file.write(f"{time.time() - record_t_start}, {step_id}, {action_done}, {-1} \n")

                else:
                    action = action_seq[i]
                print(f"Diffu action shape: {np.array(action).shape}")
                print(f"Diffu proprio shape: {np.array(proprio).shape}")
                # print(f"Diffu action: {np.array(action)}")

                if Diffu_Crtl.use_eulerAg:
                    if Diffu_Crtl.grasp_mode == "percentage":
                        assert len(action) ==  (6 + 1), f"Action length: {len(action)} , but should be 7"
                    elif Diffu_Crtl.grasp_mode == "mtDemands":
                        if command_type == "hand_wrist_demands" :
                            assert len(action) ==  (6 + 13 + 2), f"Action length: {len(action)} , but should be 21"
                        else:
                            assert len(action) ==  (6 + 13), f"Action length: {len(action)} , but should be 19"
                else:
                    if Diffu_Crtl.grasp_mode == "percentage":
                        assert len(action) ==  (7 + 1), f"Action length: {len(action)} , but should be 8"
                    elif Diffu_Crtl.grasp_mode == "mtDemands":
                        if command_type == "hand_wrist_demands" :
                            assert len(action) ==  (7 + 13 + 2), f"Action length: {len(action)} , but should be 22"
                        else:
                            assert len(action) ==  (7 + 13), f"Action length: {len(action)} , but should be 20"
      
                if Diffu_Crtl.use_eulerAg and Diffu_Crtl.action_mode == "pos":
 
                    noise = np.random.normal(0, 0.001, (action[0:2]).shape) * 0
                    action[0:2] = action[0:2] + noise
                    print("noise: ", noise)

                    noise = np.random.normal(0, 10, (action[6:]).shape) *0
                    action[6:] = action[6:] + noise
                    
                    # action = action + noise

                # get orientation based on the action
                if Diffu_Crtl.use_eulerAg:
                    
                    if Diffu_Crtl.action_mode == "vel":
                        scaler = 0.2
                        state_quaternion = [ori_x, ori_y, ori_z, ori_w]
                        state_euler = quat_to_euler(state_quaternion) # current euler angles
                        state_next_euler = [
                                                state_euler[0] + action[3]*scaler, 
                                                state_euler[1] + action[4]*scaler, 
                                                state_euler[2] + action[5]*scaler
                                                ]
                    elif Diffu_Crtl.action_mode == "pos":
                        state_quaternion = [ori_x, ori_y, ori_z, ori_w]
                        state_next_euler = [
                                                action[3], 
                                                action[4], 
                                                action[5]
                                                ]
                    state_next_quaternion = euler_to_quat(state_next_euler)
                    print(" we are using euler angles for the action ===============")
                    if np.dot(state_next_quaternion, state_quaternion) < 0:
                        state_next_quaternion = -state_next_quaternion
                
                else:
                    if Diffu_Crtl.action_mode == "vel":
                        scaler = 0.2
                        state_next_quaternion = [
                                                ori_x + action[3]*scaler, 
                                                ori_y + action[4]*scaler, 
                                                ori_z + action[5]*scaler, 
                                                ori_w + action[6]*scaler
                                                ]
                    elif Diffu_Crtl.action_mode == "pos":
        
                        state_next_quaternion = [
                                                action[3], 
                                                action[4], 
                                                action[5], 
                                                action[6],
                                                ]
                pose_demand = []
                if Diffu_Crtl.action_mode == "vel":
                    scaler = 0.2
                    pose_demand.append(action[0]*scaler)
                    pose_demand.append(action[1]*scaler)
                    pose_demand.append(action[2]*scaler)

                    pose_demand.append(state_next_quaternion[0])
                    pose_demand.append(state_next_quaternion[1])
                    pose_demand.append(state_next_quaternion[2])
                    pose_demand.append(state_next_quaternion[3])
                    pose_demand.append(1.0) # 1 for vel velocity control


                elif Diffu_Crtl.action_mode == "pos":
                    pose_demand.append((action[0] ))
                    pose_demand.append((action[1] ))
                    pose_demand.append((action[2] ))

                    pose_demand.append(state_next_quaternion[0])
                    pose_demand.append(state_next_quaternion[1])
                    pose_demand.append(state_next_quaternion[2])
                    pose_demand.append(state_next_quaternion[3])
                    pose_demand.append( 0.0) # 0 for pos position

                if Diffu_Crtl.use_eulerAg:
                    arm_dof = 6
                else:
                    arm_dof = 7

                if command_type == "hand_wrist_demands" :
                    bridge.publish_franka_pose(pose_demand[:-1])
                    print("publish_franka_pose: ===== ", pose_demand[:-1])
                else:
                    bridge.publish_hand_transform_pose(pose_demand)
                    print("publish_hand_transform_pose: ", pose_demand)
                    raise KeyError 

                
                
                if Diffu_Crtl.grasp_mode == "percentage":
                    grasp_percentage = action[ arm_dof ]
                    if bridge.gamepad_L1 == 1:
                        bridge.publish_hand_grasp_percentage(grasp_percentage)
                elif Diffu_Crtl.grasp_mode == "mtDemands":
                    grasp_mtDemands = [ action[i] for i in range( arm_dof, len(action) )]
                    hand_demand = grasp_mtDemands
                    if bridge.gamepad_L1 == 1:
            
                        if command_type == "hand_wrist_demands":
                            hand_demand = grasp_mtDemands[0:13]
                            wrist_demand = grasp_mtDemands[13:15]
                            bridge.publish_hand_servo_mt(hand_demand)
                            bridge.publish_wrist_joint_mt(wrist_demand)
                            Diffu_Crtl.last_handwrist_demand = grasp_mtDemands

                        else:
                            bridge.publish_hand_servo_mt(grasp_mtDemands)
  
                time.sleep(0.1)
                if i == len(action_seq) - 2:
                    print("update the obs horizon")
                    frame_dict = get_camera_frame(cap, cam_pi, thirdPersonCamera=thirdPersonCamera)
                    resized_img_dic, proprio, t_pred = Diffu_Crtl.get_obs(frame_dict, bridge)
                    Diffu_Crtl.diffusion_model.update_obs_horizon(resized_img_dic, proprio)

                print("\n")

            print("time_action_seq excution: ", time.time() - time_action_start, "len(action): ", len(action_seq))
        


        if record_traj:

            record_t = time.time() - record_t_start
            control_mode = Ctrl_Switch.model

            if Ctrl_Switch.model == "vla":
                hand_demand = [-1] * 15 # dummy values
                grasp_percentage_rec = grasp_percentage
                diff_action_done = -1 # dummy value

            elif Ctrl_Switch.model == "diffu":
                hand_demand = grasp_mtDemands
                grasp_percentage_rec = -1 # dummy value
                diff_action_done = action_done

            fr_pose_x = float(bridge.franka_pose["data"][0])
            fr_pose_y = float(bridge.franka_pose["data"][1])
            fr_pose_z = float(bridge.franka_pose["data"][2])
            fr_pose_ori_x = float(bridge.franka_pose["data"][3])
            fr_pose_ori_y = float(bridge.franka_pose["data"][4])
            fr_pose_ori_z = float(bridge.franka_pose["data"][5])
            fr_pose_ori_w = float(bridge.franka_pose["data"][6])


            # Get proprio from Robot
            pos_x = float(bridge.hand_transform["data"][0])
            pos_y = float(bridge.hand_transform["data"][1])
            pos_z = float(bridge.hand_transform["data"][2])
            ori_x = float(bridge.hand_transform["data"][3])
            ori_y = float(bridge.hand_transform["data"][4])
            ori_z = float(bridge.hand_transform["data"][5])
            ori_w = float(bridge.hand_transform["data"][6])

            arm_tcp_pose = bridge.ur_tcp_pose["data"]

            spring_pos = bridge.spring_pos
            if knob_task:
                knob_angle = knob.angle
                if knob_angle is not None:
                    if knob_angle > 180:
                        print("knob angle: ", knob_angle)
                        raise ValueError("Knob angle is greater than 180 degrees")
            else:
                knob_angle = -1 # dummy value

            print("knob_angle : ", knob_angle)
            with open(record_class.saving_csv_path, "a") as file:
                        file.write(f"{record_t},{step_id},{pos_x},{pos_y},{pos_z},{ori_x},{ori_y},{ori_z},{ori_w},\
                                   {fr_pose_x},{fr_pose_y},{fr_pose_z},{fr_pose_ori_x},{fr_pose_ori_y},{fr_pose_ori_z},{fr_pose_ori_w}, \
                                   {grasp_percentage_rec}, \
                                    {hand_demand[0]},{hand_demand[1]},{hand_demand[2]},{hand_demand[3]},{hand_demand[4]},{hand_demand[5]},{hand_demand[6]},{hand_demand[7]},{hand_demand[8]},{hand_demand[9]},{hand_demand[10]},{hand_demand[11]},{hand_demand[12]}, \
                                    {hand_demand[13]},{hand_demand[14]}, \
                                    {diff_action_done}, \
                                    {arm_tcp_pose[0]}, {arm_tcp_pose[1]}, {arm_tcp_pose[2]}, {arm_tcp_pose[3]}, {arm_tcp_pose[4]}, {arm_tcp_pose[5]},  \
                                    {control_mode}, \
                                    {spring_pos[0]}, {spring_pos[1]}, {spring_pos[2]}, {spring_pos[3]}, {spring_pos[4]}, {spring_pos[5]},\
                                    {knob_angle}, \
                                    \n")
            step_id += 1


import roslibpy

import time
from sensor_msgs.msg import Joy, JointState
from helper_functions.gamepad_functions import GamepadFunctions




class Bridge_control:

    def __init__(self) -> None:

        self.ros_client = roslibpy.Ros(host='localhost', port=9090)
        self.ros_client.run()

        self.gp = GamepadFunctions()
        # # Publishers -----------------------------------------
        
        self.hand_servo_mt_publisher = roslibpy.Topic(self.ros_client, '/adapt_1/hand/servo_demand', 'sensor_msgs/JointState') # '/hand/servo_demand'
        self.hand_servo_mt_publisher.advertise()
        self.target_hand_servo_names = ['Thumb_CMC2', 'Thumb_CMC1', 'Index_MCP', 'Middle_MCP', 'Ring_MCP', 'Pinky_MCP', 'Pinky_PIP_DIP', 'Ring_PIP_DIP', 'Middle_PIP_DIP', 'Index_PIP_DIP', 'Thumb_MCP', 'Thumb_IP', 'Finger_MCP_Spread']

        # Subscribers -----------------------------------------
        self.gamepad_subscriber = roslibpy.Topic(self.ros_client, '/gamepad', 'sensor_msgs/Joy')
        self.gamepad_subscriber.subscribe(self.gamepad_callback)



    # Publisher Functions -----------------------------------------
    def publish_hand_servo_mt(self, mt_demands):
        # Create a message  

        message = roslibpy.Message({
            "header": {"stamp": { "sec": 0,"nsec": 0 },"frame_id": ""},
            "name":list(self.target_hand_servo_names) ,
            "position":list(mt_demands)
            })

        self.hand_servo_mt_publisher.publish(message)


    # Subscriber Functions -----------------------------------------
    def gamepad_callback(self, gamepad_raw_msg:Joy):
        self.gamepad_raw_msg = gamepad_raw_msg
        # print(f'Gamepad: {gamepad_raw_msg}')
        self.gamepad_L1 = gamepad_raw_msg["buttons"][10]
        self.gamepad_L2 = gamepad_raw_msg["buttons"][11]
        self.gamepad_left = gamepad_raw_msg["buttons"][7]



if __name__ == "__main__":
    bridge = Bridge_control()

    mt_limit_0_11 = [0, 100, 200, 200,  100,  0] # 0 - 200 for motor 0 - 11
    mt_limit_12 = [0, 20, 40, 40, 20, 0 ] # 0 - 50 for motor 12
    

    grasp_mtDemands = [0] * 13
    bridge.publish_hand_servo_mt(grasp_mtDemands)
    time.sleep(3)
    
    for i in range(12):
        for command in mt_limit_0_11:
            grasp_mtDemands = [0] * 13
            grasp_mtDemands[i] = command
            bridge.publish_hand_servo_mt(grasp_mtDemands)
            time.sleep(0.5)

    i = 12
    for command in mt_limit_12:
        grasp_mtDemands = [0] * 13
        grasp_mtDemands[i] = command
        bridge.publish_hand_servo_mt(grasp_mtDemands)
        time.sleep(0.5)
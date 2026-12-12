from typing import List

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from helper_functions.motor_regulator import MotorRegulator
from helper_functions.hand_regulator import HandRegulator

from sensor_msgs.msg import Joy
from helper_functions.gamepad_functions import GamepadFunctions
import rclpy.qos

import numpy as np
from copy import deepcopy as cp
import time

class HandControllerNode(Node):

    def __init__(self):
        super().__init__('hand_controller_node')

        ## Subscribers
        # --> Demand position for the hand only (13 dof in treated servo space)               
        self.hand_servo_demand_subscriber = self.create_subscription(Float64MultiArray, '/hand/servo_demand', self.hand_servo_demand_callback, rclpy.qos.qos_profile_sensor_data)
        
        # --> Demand position for the wrist only (2 dof in treated servo space)
        self.wrist_servo_demand_subscriber = self.create_subscription(Float64MultiArray, '/wrist/servo_demand', self.wrist_servo_demand_callback, rclpy.qos.qos_profile_sensor_data)
        
        # --> Current position from the dynamixel (15 dof in raw servo space)
        self.dynamixel_state_subscriber = self.create_subscription(JointState, '/dynamixel_joint_state_publisher/joint_states', self.dynamixel_callback, 10)


        ## Publishers
        # --> The joint positions (MCP, PIP, ...) of the hand and wrist
        self.hand_wrist_joint_publisher = self.create_publisher(JointState, '/hand_wrist/joint_states', 10)
        
        # --> Position commands for the dynamixel motors
        self.dynamxiel_joint_publisher = self.create_publisher(Float64MultiArray, '/dynamixel_position_controller/commands', 10)
        
        # --> Publishing the demand servo positions
        self.servo_position_publisher = self.create_publisher(Float64MultiArray, '/hand_wrist/servo_positions', 10)

        self.mainloop = self.create_timer(0.001, self.mainloop_callback) 

        # Gamepad
        self.gp = GamepadFunctions()
        self.gamepad_subscriber = self.create_subscription(Joy, '/gamepad', self.gamepad_callback, rclpy.qos.qos_profile_sensor_data)
        self.gp_R2_pressed = False
        self.returning = False
        # self.backinit_step = 0
        # self.backinit_steps =  100

        # Decay constant (0 = No decay, 1 = Full decay --> nothing changes)
        self.decay = 0.85

        # Class instances
        self.motor_regulator = MotorRegulator()
        self.hand_regulator = HandRegulator()

        # Current position of the servos + a combined hand/wrist demand position
        self.current_servo_position = None
        self.raw_demand_servo_position = None


        self.Thumb_CMC2_offset = 30
        # 30 for paper, only keep compenstation 
        # 0 for tape,
        # 30 for peper


    
    def gamepad_callback(self, gamepad_raw_msg:Joy):
        self.gp.convert_joy_msg_to_dictionary(gamepad_raw_msg)


    def mainloop_callback(self):
        if self.raw_demand_servo_position is None:
            return


        ##############################
        # print("self.current_servo_position    ", self.current_servo_position)
        # print("self.raw_demand_servo_position ", self.raw_demand_servo_position)
        # print("")
        

        if self.gp.button_data["L1"] != 1:
        # if True:
            if self.gp.button_data["R2"] == 1:
                if self.gp_R2_pressed == False:
                    self.gp_R2_pressed = True
                    self.R2_t = time.time()
                else:
                    if time.time() - self.R2_t > 1:
                        self.returning = True

                        self.raw_demand_servo_position = {'Index_MCP': 0.0, 'Index_PIP_DIP': 0.0, 'Middle_MCP': 0.0, 'Middle_PIP_DIP': 0.0, 'Ring_MCP': 0.0,
                                        'Ring_PIP_DIP': 0.0, 'Pinky_MCP': 0.0, 'Pinky_PIP_DIP': 0.0,
                                            'Thumb_CMC1': 0.0, 'Thumb_CMC2': 194.2, 'Thumb_MCP': 0.0, 'Thumb_IP': 0.0, 'Finger_MCP_Spread': 0.0,
                                            
                                            'Wrist_Left': -29, 'Wrist_Right': -29}
                        

                        print("Resetting Hand to initial pose ")

                    """

                    /hand_wrist/joint_states sensor_msgs.msg.JointState(header=std_msgs.msg.Header(stamp=builtin_interfaces.msg.Time(sec=1726075254, nanosec=999656802), frame_id=''), n

                    ame=['Index_MCP', 'Index_PIP', 'Index_DIP', 'Middle_MCP', 'Middle_PIP', 'Middle_DIP', 'Ring_MCP', 'Ring_PIP', 'Ring_DIP', 'Pinky_MCP', 'Pinky_PIP', 'Pinky_DIP', 'Thumb_CMC', 'Thumb_CMC_Orth', 'Thumb_MCP', 'Thumb_IP', 'Index_MCP_Orth', 'Middle_MCP_Orth', 'Ring_MCP_Orth', 'Pinky_MCP_Orth', 'left_gear', 'right_gear', 'middle_block', 'central_gear'], 
                    position=[-0.009442457179299198, 0.0007979020159108565, 0.0005319042056690141, -0.03224761295992342, -0.00582186780890434, -0.0038828609400365305, -0.0010226236427395541, -0.00529127794904226, -0.0035288537113274078, 0.0002728091810974231, 0.0008387767030523419, 0.0005591507942984762, 0.001131669432302643, -1.3519483960989722, -0.00918577239135226, -0.009695063528890237, 0.17445480470850463, 0.0, -0.17445480470850463, -0.2616822070627569, -0.46087600805117895, -0.5294619955842277, -0.49516900181770335, 0.05878798951000169], velocity=[], effort=[])


                    /hand_wrist/servo_positions std_msgs.msg.Float64MultiArray(layout=std_msgs.msg.MultiArrayLayout(dim=[], data_offset=0), data=
                    [0.5410129446068481, -0.07618094001301756, 1.8476521219749884, 0.5566434176734703, 0.05859201875927056, 0.5058547963020317, -0.015630814689302497, -0.08008280951824531, 0.16209970568726817, 193.65234303988, 0.5273449038156741, 0.5566434176734703, 0.015624098185664792, 
                    
                    33.00781267521238, 37.91992219943809])
                    [hand_controller_node-7] 


                    dynamixel_position_controller/commands std_msgs.msg.Float64MultiArray(layout=std_msgs.msg.MultiArrayLayout(dim=[], data_offset=0), data=[-2.8099800957108707, -2.129301687433082, -2.468410359335956, -2.086137131054933, -2.1618034749293256, -2.086137131054933, 0.5015114870256207, -2.348371171056928, -2.5388507319420683, -2.4085543677521746, -2.6179938779914944, -2.383596568259627, -0.33161255787892263, -0.06469308569375844, 0.8356973982453545])


                    """
            else:
                self.gp_R2_pressed = False
                self.returning = False
        ###################################
    


        # Apply decay
        raw_demand = cp(self.raw_demand_servo_position)        
        curr_pos = cp(self.current_servo_position)

        if self.gp.button_data["L1"] == 1 or self.returning:
            for i, motion_name in enumerate(raw_demand.keys()):    
                raw_demand[motion_name] = curr_pos[motion_name]*self.decay + raw_demand[motion_name]*(1-self.decay)
        else:
            raw_demand = cp(curr_pos)
            
                
        # Check servo limits
        wrist_limited_demand, _ = self.hand_regulator.check_wrist_pitch_yaw_limit(raw_demand)
        servo_demand = self.motor_regulator.check_motor_limits(wrist_limited_demand)
        
        # Convert to raw motor commands
        motor_demand = self.motor_regulator.treated_to_raw_motor_pos(servo_demand)

        # Publish
        dynamixel_pos_demand = Float64MultiArray()
        dynamixel_pos_demand.data = motor_demand
        self.dynamxiel_joint_publisher.publish(dynamixel_pos_demand)
        # print("/dynamixel_position_controller/commands", dynamixel_pos_demand)
        # print("")


    def hand_servo_demand_callback(self, msg: Float64MultiArray):
        
        if self.raw_demand_servo_position is None:
            return
        
        names = self.motor_regulator.treated_motor_order
        for i in range(13):
            self.raw_demand_servo_position[names[i]] = msg.data[i]

        # print("self.raw_demand_servo_position", msg.data[9])
        # self.raw_demand_servo_position["Thumb_CMC2"] -= (self.Thumb_CMC2_offset )
        # print("self.raw_demand_servo_position[Thumb_CMC2] ", self.raw_demand_servo_position["Thumb_CMC2"])

        # /hand_wrist/servo_positions std_msgs.msg.Float64MultiArray(layout=std_msgs.msg.MultiArrayLayout(dim=[], data_offset=0), 
        # data=[0.8925764415657511, -0.07618094001301756, 1.7597612477352698, 0.5566434176734703, 0.05859201875927056, 0.5058547963020317, 2.972645249082973, -0.08008280951824531, 0.16209970568726817, 191.2792979731439, 0.5273449038156741, 0.38086166919403297, -0.0722667760540574, 32.832031780506576, 41.699222961557055])


                
    def wrist_servo_demand_callback(self, msg: Float64MultiArray):
        if self.raw_demand_servo_position is None:
            return
        
        self.raw_demand_servo_position["Wrist_Left"] = msg.data[0]
        self.raw_demand_servo_position["Wrist_Right"] = msg.data[1]

        ########################################
        names = self.motor_regulator.treated_motor_order
        if self.raw_demand_servo_position[names[0]] == 0 and self.raw_demand_servo_position[names[1]] == 0 and self.raw_demand_servo_position[names[2]] == 0 and self.raw_demand_servo_position[names[3]] == 0 and self.raw_demand_servo_position[names[4]] == 0 and self.raw_demand_servo_position[names[5]] == 0 and self.raw_demand_servo_position[names[6]] == 0 and self.raw_demand_servo_position[names[7]] == 0 and self.raw_demand_servo_position[names[8]] == 0 and self.raw_demand_servo_position[names[10]] == 0 and self.raw_demand_servo_position[names[11]] == 0 and self.raw_demand_servo_position[names[12]] == 0:
            self.raw_demand_servo_position["Wrist_Left"] = -29
            self.raw_demand_servo_position["Wrist_Right"] = -29

        ########################################

    def dynamixel_callback(self, motor_msg: JointState):

        if self.motor_regulator.is_communication_success(motor_msg):

            self.current_servo_position = self.motor_regulator.raw_motor_pos_to_treated(motor_msg)

            if self.raw_demand_servo_position is None:
                self.raw_demand_servo_position = cp(self.current_servo_position)

            hand_wrist_joint_positions = self.hand_regulator.servo_pos_to_hand_wrist_pos(self.current_servo_position)

            for i, name in enumerate(hand_wrist_joint_positions["name"]):
                if i < 20:
                    params = self.hand_regulator.hand_config["sim params"][name]
                    hand_wrist_joint_positions["angle"][i]  = hand_wrist_joint_positions["angle"][i] * params["dir"] + np.radians(params["offset"])

            # Publish hand joint information
            out_msg = JointState() 
            out_msg.header.stamp = self.get_clock().now().to_msg()
            out_msg.name = hand_wrist_joint_positions["name"]
            out_msg.position = hand_wrist_joint_positions["angle"]
            self.hand_wrist_joint_publisher.publish(out_msg)
            # print('/hand_wrist/joint_states', out_msg)
            # print("")

            # Publish tendon joint information
            servo_position = Float64MultiArray()
            servo_position.data = list(self.current_servo_position.values())
            servo_position.data[9] += self.Thumb_CMC2_offset # compensate for the offset for the thumb CMC2 - feedback control
            self.servo_position_publisher.publish(servo_position)
            # print('/hand_wrist/servo_positions', servo_position)
            # print("shape", len(servo_position.data))    
            print("")

        else:
            print("\n\n!!! COMMUNICATION ERROR DETECTED !!!\n\n")
    

def main(args=None):
    rclpy.init(args=args)

    hand_controller_node = HandControllerNode()

    rclpy.spin(hand_controller_node)

    hand_controller_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
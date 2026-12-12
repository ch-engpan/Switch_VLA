import rclpy
from rclpy.node import Node
import rtde_control
import rtde_receive
from sensor_msgs.msg import Joy
from helper_functions.gamepad_functions import GamepadFunctions
from std_msgs.msg import Float64MultiArray
from scipy.spatial.transform import Rotation as R
from scipy.spatial.transform import Slerp
from copy import deepcopy as cp
from helper_functions.utility import broadcast_tf
from tf2_ros import TransformBroadcaster
import numpy as np
from helper_functions.utility import Key
import time

def offset_init_pose():
        
        init_pose_pepper = np.array([ 0.32732051,  0.09599746,  0.345,        -1.18509267,  1.53678528,  0.01133829])

        init_postit = np.array([0.3948411268059356, 0.014419653617791062, 0.46, -0.9166655380615069, 1.6952470845758063, -0.4329834517296172])
        init_postit = np.array([0.28507032577752456, 0.22661869427585976, 0.4617231511614086, 0.6275086866386699, -0.510982976332837, -0.05601597034155234, -0.5848003566669069])
        
        init_pose = init_postit
# 
        dx =     0 * 0.05
        dy =     0 * 0.05

        angle = np.radians(-30)
        rot = np.array([[np.cos(angle), -np.sin(angle)],
                        [np.sin(angle), np.cos(angle)]])
        delta = np.array([dx, dy])
        new_delta = np.matmul(rot, delta)
        # print(new_delta)
        
        new_pose = cp(init_pose)
        new_pose[0] += new_delta[0]
        new_pose[1] += new_delta[1]
        print("new_pose ", new_pose)
        input("Press Enter to continue...")
        return new_pose

class URTipControllerNode(Node):

    def __init__(self):
        super().__init__('ur_tip_controller_node')

        self.gp = GamepadFunctions()
        self.gp_R2_pressed = False

        init_label = "init_0"   # init_0, init_over_box, init_right_down, init_left_down

        if init_label == "init_0":
            # self.init_pose = np.array([0.33991104197507993, 0.3430959925000193, 0.3938662029652845 + 0.02, -1.5410218621658776, 1.3813529294590847, 0.011073025732079892]) # init_0
            self.init_pose = np.array([0.3948411268059356, 0.014419653617791062, 0.46, -0.9166655380615069, 1.6952470845758063, -0.4329834517296172])
            self.init_pose = np.array([0.36091466960666496, -0.07461754954975333, 0.4762001618779766, -0.9571259691497702, 1.5599716587137764, -0.3602526775918921])
                                      
            # self.init_pose_list = np.array(  [ [0.30967400203533807, 0.20565046994019642, 0.38130876496341515, -0.5349681292968127, 0.3602240300252115, 0.1857847299629384, 0.741304109621458],
            #                         [0.32098645010326393, 0.21180190052573558, 0.38160191265875454, -0.5105830501991957, 0.355565896296315, 0.17748586919945503, 0.7624805626865498],
            #                         [0.31115910016190296, 0.23961497889346545, 0.37378882081732356, -0.493850534577932, 0.32221250452462036, 0.16684811323731716, 0.7902230435353108],
            #                         [0.31692394634261534, 0.192920836236577, 0.35830843161554016, -0.5543430519781523, 0.34267484832168144, 0.1815042009680787, 0.7364332651925766],
            #                         [0.31696714561540795, 0.19611525139465913, 0.3598143958566725, -0.5489542397934343, 0.3381960205624967, 0.1818009353126332, 0.742442667286812],
            #                         [0.3267078870115544, 0.21831874093880752, 0.3812774294845978, -0.47645037788770045, 0.3363703559710395, 0.1948928515509665, 0.7885853139952054],
            #                         [0.30721096527347724, 0.18217669690014301, 0.36162123839064764, -0.5502744024095004, 0.34574571073685295, 0.1807972948993488, 0.7382210534230337], ])
            # self.init_pose = np.mean(self.init_pose_list, axis=0)
        
        # offset test for diffusion model 
        # self.init_pose = offset_init_pose()


        self.base_rot = 45

        self.backinit_step = 0
        self.backinit_steps = 2000

        # arm_IP = "10.42.0.1"
        arm_IP = "192.168.1.10"
        arm_IP = "10.42.0.10"
        arm_IP = "169.254.130.80"
        arm_IP = "192.168.125.3"

        # arm_IP = "169.254.118.100"
        
        self.ctrl = rtde_control.RTDEControlInterface(arm_IP)
        self.recv = rtde_receive.RTDEReceiveInterface(arm_IP)

        self.ctrl.setTcp([0,0,0,0,0,0])
        self.ctrl.endTeachMode()

        # Timer callbacks
        self.ur_true_pose = self.create_timer(0.001, self.ur_pose_callback) 
        self.move_ur = self.create_timer(0.01, self.ur_motion_callback) 
        self.freedrive = self.create_timer(0.01, self.freedrive_callback) 

        # TF related
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Publishers
        self.ur_current_pose_publisher = self.create_publisher(Float64MultiArray, '/franka/pose', rclpy.qos.qos_profile_sensor_data) # arm pose in world (AVP) coordinate framework
        self.ur_tcp_pose_publisher = self.create_publisher(Float64MultiArray, '/ur/tcp_pose', rclpy.qos.qos_profile_sensor_data) # arm pose in arm coordinate framework
        
        # Subscribers
        self.ur_pose_demand_subscriber = self.create_subscription(Float64MultiArray, '/franka/pose_demand', self.ur_pose_demand_callback, rclpy.qos.qos_profile_sensor_data)
        self.gamepad_subscriber = self.create_subscription(Joy, '/gamepad', self.gamepad_callback, rclpy.qos.qos_profile_sensor_data)
        self.ur_tcp_demand_subscriber = self.create_subscription(Float64MultiArray, '/ur/tcp_pose_demand', self.ur_tcp_demand_callback, rclpy.qos.qos_profile_sensor_data)
        
        self.key = Key()

        # Variables
        self.ur_demand_pose = None
        self.ur_tcp_demand = None
        self.ur_tcp_control_active = False
        self.init_orit = False

        print("UR tip controller started")

    # This constantly gets the current pose of the UR
    def ur_pose_callback(self):
        raw_pose = self.recv.getActualTCPPose()
        self.raw = raw_pose
        # print("Current UR pose ", raw_pose)
        msg = Float64MultiArray()
        msg.data = raw_pose
        self.ur_tcp_pose_publisher.publish(msg)
        # print("ur_tcp_pose ", raw_pose)
        # print("ur_tcp_pose ", len(raw_pose))

        # convert pose in UR coodinate framework -> that in world (AVP) coodinate framework
        base_rot_m = R.from_euler("z", self.base_rot, degrees=True).as_matrix() 
        raw_rot_m = R.from_rotvec(raw_pose[3:], degrees=False).as_matrix()

        trans = np.matmul(base_rot_m, raw_pose[:3])
        quat_m = np.matmul(base_rot_m, raw_rot_m)
        quat = R.from_matrix(quat_m).as_quat()

        broadcast_tf("world", "ur", trans, quat, self.tf_broadcaster, self.get_clock().now().to_msg())

        msg = Float64MultiArray()
        msg.data = list(trans) + list(quat)
        # print("Current UR pose ", msg.data)
        # print("")
        self.ur_current_pose_publisher.publish(msg)
        # print("/franka/pose ", msg.data)

        if self.ur_demand_pose is None:
            self.ur_demand_pose = raw_pose

    # This constantly gets any demand pose and keeps it saved in a shared variable
    def ur_pose_demand_callback(self, msg:Float64MultiArray):

        print("/franka/pose_demand", msg.data)
        # convert demand pose in world (AVP) coodinate framework  -> that in UR coodinate framework 
        reverse_base_rot_m = R.from_euler("z", -1 * self.base_rot, degrees=True).as_matrix() 
        demand_quat_m = R.from_quat(msg.data[3:]).as_matrix()
        demand_trans = msg.data[:3]

        quat_m = np.matmul(reverse_base_rot_m, demand_quat_m)
        rot = R.from_matrix(quat_m).as_rotvec()

        trans = np.matmul(reverse_base_rot_m, demand_trans)

        self.ur_demand_pose = list(trans) + list(rot)


    def ur_tcp_demand_callback(self, msg:Float64MultiArray):
        print("/ur/tcp_pose_demand", msg.data)
        self.ur_tcp_demand = msg.data[:6]
        if msg.data[-1] == 1: # last element is the control signal to determine if the TCP control is active
            self.ur_tcp_control_active = True
            self.init_orit = False  
        elif msg.data[-1] == 0:
            self.ur_tcp_control_active = False
            self.init_orit = True
        else:
            self.ur_tcp_control_active = False
            self.init_orit = False

    def rot_damping (self, demand_rotvec, curr_rotvec):
        raw_q = R.from_rotvec(curr_rotvec).as_quat()
        demand_q = R.from_rotvec(demand_rotvec).as_quat() 

        slerp = Slerp([0, 1], R.from_quat([demand_q, raw_q]))
        target_R = slerp([0.9])
        damped_demand_q = target_R.as_quat()[0]

        damped_demand_rotvec = R.from_quat(damped_demand_q).as_rotvec()

        return damped_demand_rotvec




    def ur_motion_callback(self):
        # from /franka/pose_demand
        if self.ur_demand_pose is None:
            return
        
        ############################################ UR TCP control
        # from /ur/tcp_pose_demand
        if self.ur_tcp_demand is not None and self.ur_tcp_control_active:
            print("use TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP TCP control")
            self.ur_demand_pose = []
            self.ur_demand_pose = cp(self.ur_tcp_demand) # use the tcp demand instead of the franka pose demand
        
            raw_q = R.from_rotvec(self.raw[3:]).as_quat()
            demand_q = R.from_rotvec(self.ur_demand_pose[3:]).as_quat() 

            slerp = Slerp([0, 1], R.from_quat([demand_q, raw_q]))
            target_R = slerp([0.9])
            damped_demand_q = target_R.as_quat()[0]

            damped_demand_rotvec = R.from_quat(damped_demand_q).as_rotvec()

            for i in range(3):
                self.ur_demand_pose[i+3] = damped_demand_rotvec[i]
        ############################################

        # Velocity limiting
        trans_vector = np.array([self.ur_demand_pose[0] - self.raw[0], 
                                self.ur_demand_pose[1] - self.raw[1],
                                self.ur_demand_pose[2] - self.raw[2]])
        
        trans_vector_norm = np.linalg.norm(trans_vector)
        max_norm = 0.005  # max velocity limit of arm 
        # max_norm = 0.00005
        if trans_vector_norm > max_norm: # 0.1mm / 2ms = 0.05 m/s = 5cm/s
            trans_vector = (trans_vector / trans_vector_norm) * max_norm

        target = cp(self.raw)
        # print("self.raw  ", self.raw)
        for i in range(3):
            target[i] += trans_vector[i]
            target[i+3] = self.ur_demand_pose[i+3]
        # print("target ", target)
        # print(" ")
        
        velocity = 0.1; acceleration = 0.1; dt_temp = 1.0/500; lookahead_time = 0.05; gain = 100

        ###################### to get good oorientation for diffusion model
        if self.init_orit:
            for i in range(3):
                damped_init_rotvec = self.rot_damping(self.init_pose[3:], self.raw[3:])
                target[i+3] = damped_init_rotvec[i]
        ######################

        pose = target

        ######################
        if self.gp.button_data["L1"] != 1:
        # if True:
            if self.gp.button_data["R2"] == 1:
                if self.gp_R2_pressed == False:
                    self.gp_R2_pressed = True
                    self.R2_t = time.time()
                else:
                    if time.time() - self.R2_t > 1 and self.backinit_step < self.backinit_steps:
                        # raw_demand = cp(self.current_servo_position)
                        # print("self.raw[:6]", self.raw[:6])
                        pose = (self.init_pose  - self.raw[:6]) * self.backinit_step/self.backinit_steps + self.raw[:6]
                        self.backinit_step += 1
                        self.t_start = self.recv.initPeriod()
                        # print(" R2 pressed   pose ", pose)
                        self.ctrl.servoL(pose, velocity, acceleration, dt_temp, lookahead_time, gain)
                        self.ctrl.waitPeriod(self.t_start)
                        print("Resetting arm to initial pose  percentage ", self.backinit_step/self.backinit_steps)
            else:
                self.gp_R2_pressed = False
                self.backinit_step = 0
        ######################


        
        # print("L1 pressed   pose ", pose)
        if self.gp.button_data["L1"] == 1:
            
            self.t_start = self.recv.initPeriod()
            self.ctrl.servoL(pose, velocity, acceleration, dt_temp, lookahead_time, gain)
            self.ctrl.waitPeriod(self.t_start)
            if hasattr(self, 't1'):
                print("Hz: ", 1.0/(time.time() - self.t1))
            self.t1 = time.time()
            

    def gamepad_callback(self, gamepad_raw_msg:Joy):
        self.gp.convert_joy_msg_to_dictionary(gamepad_raw_msg)

    def freedrive_callback(self):
        # return
        if self.gp.if_button_pressed("circle"):
            print("Freedrive!!")
            self.ctrl.teachMode()

        if self.gp.if_button_pressed("cross"):
            print("End Freedrive!!")
            self.ctrl.endTeachMode()
        
            
def main(args=None):
    rclpy.init(args=args)

    ur_tip_controller_node = URTipControllerNode()

    rclpy.spin(ur_tip_controller_node)

    ur_tip_controller_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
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
        # init_tape = np.array([0.544, 0.382, 0.424, -1.5410218621658776, 1.3813529294590847, 0.011073025732079892])
        init_tape = np.array([ 0.53730127,  0.27039746,  0.424,      -1.54102186,  1.38135293,  0.01107303])
        init_pose = init_pose_pepper

        dx =   0 * 0.05
        dy =   0 * 0.05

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
            self.init_pose = np.array([0.33991104197507993, 0.3430959925000193, 0.3938662029652845 + 0.02, -1.5410218621658776, 1.3813529294590847, 0.011073025732079892]) # init_0
            self.init_pose = np.array([-0.4913412591865338, 0.08460659680076549, 0.48063856071239797, -2.371903998409572, -1.4196772957201176, 1.0731194162148245])
            self.init_pose = np.array([-0.22774737641566675, -0.05545565688867353, 0.4292600219667153, 2.410845326648904, 0.758980639043975, -1.007684939899043])

        elif init_label == "init_over_box":
            self.init_pose = np.array([0.544, 0.382, 0.424, -1.5410218621658776, 1.3813529294590847, 0.011073025732079892]) # init over_box
            self.init_pose = np.array([0.620, 0.313, 0.413, -1.5410218621658776, 1.3813529294590847, 0.011073025732079892]) # init over_box

        elif init_label == "init_right_down":
            # self.init_pose = np.array( [0.6690107204336433, 0.07517534937682502, 0.3625701608532292, -1.1282086199312706, 1.530091260502992, -0.279224556397598])     # init right_down
            self.init_pose = np.array([0.5859720347934703, 0.09051862163244172, 0.2704547402256732, -0.9338058513894388, 1.6700400492874552, -0.32722177992970164]) # init right_down
        elif init_label == "init_left_down":
            self.init_pose = np.array([0.5101667994101853, 0.12545071522389212, 0.34789259221464813, -1.3120195957325334, 1.4494373783267596, -0.09304166522824517]) # init left_down

            # [0.48098551886423424, 0.0916724703457212, 0.2907150529001866, -1.0887920871827317, 1.3664990106412882, -0.07441975975428065]
            self.init_pose = np.array([0.47666277059507856, 0.1333277743027959, 0.3124028382888122, -1.1850926710490075, 1.5367852803048447, 0.011338291361200417]) # init left_down
            self.init_pose = np.array([0.360, 0.1926, 0.40, -1.1850926710490075, 1.5367852803048447, 0.011338291361200417]) # init left_down
        

        # offset test for diffusion model 
        # self.init_pose = offset_init_pose()



        self.backinit_step = 0
        self.backinit_steps = 2000

        # arm_IP = "10.42.0.1"
        arm_IP = "192.168.1.10"
        arm_IP = "10.42.0.10"
        self.ctrl = rtde_control.RTDEControlInterface(arm_IP)
        self.recv = rtde_receive.RTDEReceiveInterface(arm_IP)

        self.ctrl.setTcp([0,0,0,0,0,0])
        self.ctrl.endTeachMode()

        # Timer callbacks
        self.ur_true_pose = self.create_timer(0.001, self.ur_pose_callback)  # This constantly gets the current pose of the UR
        self.move_ur = self.create_timer(0.01, self.ur_motion_callback) 
        self.freedrive = self.create_timer(0.01, self.freedrive_callback) 
        self.z_gamepad = self.create_timer(0.01, self.ur_tcp_demand_callback)

        # TF related
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Publishers
        self.ur_current_pose_publisher = self.create_publisher(Float64MultiArray, '/franka/pose', rclpy.qos.qos_profile_sensor_data)
        self.ur_tcp_pose_publisher = self.create_publisher(Float64MultiArray, '/ur/tcp_pose', rclpy.qos.qos_profile_sensor_data)
        
        # Subscribers
        # self.ur_pose_demand_subscriber = self.create_subscription(Float64MultiArray, '/franka/pose_demand', self.ur_pose_demand_callback, rclpy.qos.qos_profile_sensor_data)
        self.gamepad_subscriber = self.create_subscription(Joy, '/gamepad', self.gamepad_callback, rclpy.qos.qos_profile_sensor_data)
        # self.ur_tcp_demand_subscriber = self.create_subscription(Float64MultiArray, '/ur/tcp_pose_demand', self.ur_tcp_demand_callback, rclpy.qos.qos_profile_sensor_data)

        self.key = Key()

        # Variables
        self.ur_demand_pose = None
        self.ur_tcp_demand = None
        self.ur_tcp_control_active = False
        self.init_orit = False
        self.joy_z = 0

        print("UR tip controller started")


    # This constantly gets the current pose of the UR
    def ur_pose_callback(self):
        raw_pose = self.recv.getActualTCPPose()
        self.raw = raw_pose
        # print("Current UR pose ", raw_pose)
        msg = Float64MultiArray()
        msg.data = raw_pose
        self.ur_tcp_pose_publisher.publish(msg)
        print("ur_tcp_pose ", raw_pose)
        print("ur_tcp_pose ", len(raw_pose))

        base_rot_m = R.from_euler("z", 0, degrees=True).as_matrix() # 135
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


    # # This constantly gets any demand pose and keeps it saved in a shared variable
    # def ur_pose_demand_callback(self, msg:Float64MultiArray):

    #     self.ur_demand_pose = xxxx


    def ur_tcp_demand_callback(self,):
        self.ur_tcp_demand = cp(self.raw)
        self.ur_tcp_demand[2] += self.joy_z * -0.005
            

        
        if True: # last element is the control signal to determine if the TCP control is active
            self.ur_tcp_control_active = True
        else:
            self.ur_tcp_control_active = False
  

    def ur_motion_callback(self):
        # from /franka/pose_demand
        if self.ur_demand_pose is None:
            return
        
        # Use UR TCP control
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

        # Velocity limiting
        trans_vector = np.array([self.ur_demand_pose[0] - self.raw[0], 
                                self.ur_demand_pose[1] - self.raw[1],
                                self.ur_demand_pose[2] - self.raw[2]])
        
        trans_vector_norm = np.linalg.norm(trans_vector)
        max_norm = 0.005  # max velocity limit of arm 
        if trans_vector_norm > max_norm: # 0.1mm / 2ms = 0.05 m/s = 5cm/s
            trans_vector = (trans_vector / trans_vector_norm) * max_norm

        target = cp(self.raw)
        for i in range(3):
            target[i] += trans_vector[i]
            target[i+3] = self.ur_demand_pose[i+3]
        
        velocity = 0.1; acceleration = 0.1; dt_temp = 1.0/500; lookahead_time = 0.05; gain = 100

        pose = target


        # Bring the arm back to the initial pose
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

        # Send the pose to the robot
        if self.gp.button_data["L1"] == 1:
            print("L1 pressed   pose ", pose)
            self.t_start = self.recv.initPeriod()
            self.ctrl.servoL(pose, velocity, acceleration, dt_temp, lookahead_time, gain)
            self.ctrl.waitPeriod(self.t_start)
            

    def gamepad_callback(self, gamepad_raw_msg:Joy):
        self.gp.convert_joy_msg_to_dictionary(gamepad_raw_msg)
        # print("gamepad_raw_msg ", gamepad_raw_msg.axes[1])
        self.joy_z = gamepad_raw_msg.axes[1]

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
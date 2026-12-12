import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from .motor_regulator import MotorRegulator
from .hand_regulator import HandRegulator

class AdaptHandDriverNode(Node):

    def __init__(self):
        super().__init__('adapt_hand_driver_node')
        self.get_logger().info('Starting ADAPT-Hand-Driver')

        # Parameters
        self.declare_parameter('is_sim', False)
        self.is_sim = self.get_parameter('is_sim').get_parameter_value().bool_value

        self.declare_parameter('has_vsa', False)
        self.has_vsa = self.get_parameter('has_vsa').get_parameter_value().bool_value

        # Class instances
        self.motor_regulator = MotorRegulator()
        self.hand_regulator = HandRegulator()

        # Current position of the servos + a combined hand/wrist demand position
        self.current_servo_data = JointState()
        self.demand_servo_positions = None
        self.demand_servo_max_currents = None

        # Setup dynamixels
        # locations can be 'all', 'block', 'hand', 'wrist', 'vsa'
        if self.has_vsa:
            loc = ["all"]
        else:
            loc = ["block", "hand", "wrist"]

        is_success = self.motor_regulator.init_dynamixels(location=loc, is_sim = self.is_sim)
        if is_success == False:
            rclpy.shutdown()

        ## Subscribers
        # --> Demand position for the hand only (13 dof in treated servo space)
        self.hand_servo_demand_subscriber = self.create_subscription(JointState, 'hand/servo_demand', self.hand_servo_demand_callback, rclpy.qos.qos_profile_sensor_data)

        # --> Demand position for the hand only (20 dof in joint space of the hand)hand_joint_demand_subscriber
        self.hand_joint_demand_subscriber = self.create_subscription(JointState, 'hand/joint_demand', self.hand_joint_demand_callback, rclpy.qos.qos_profile_sensor_data)

        # --> Demand position for the wrist only (2 dof in joint space of the wrist --> command the pitch and yaw as input)
        self.wrist_joint_demand_subscriber = self.create_subscription(JointState, 'wrist/joint_demand', self.wrist_joint_demand_callback, rclpy.qos.qos_profile_sensor_data)

        # --> Demand position for the wrist only (1 dof in treated servo space)
        if self.has_vsa:
            self.vsa_demand_subscriber = self.create_subscription(Float64, 'vsa/demand', self.vsa_demand_callback, rclpy.qos.qos_profile_sensor_data)

        ## Publishers
        # --> The estiamted joint positions (MCP, PIP, ...) of the hand and wrist
        self.est_joint_states_publisher = self.create_publisher(JointState, 'est_joint_states', rclpy.qos.qos_profile_sensor_data)

        # --> The estiamted joint positions (MCP, PIP, ...) of the hand and wrist for rviz display
        self.est_joint_states_sim_publisher = self.create_publisher(JointState, 'est_joint_states_sim', 10)

        # --> The current servo positions for all the motors in the hand
        self.current_servo_data_publisher = self.create_publisher(JointState, 'current_servo_data', rclpy.qos.qos_profile_sensor_data)

        self.mainloop = self.create_timer(0.015, self.mainloop_callback) 

    def mainloop_callback(self):
        # Read dynamixels
        info = self.motor_regulator.read_dynamixel_info(is_sim = self.is_sim)
        if info is None:
            return
        
        names = info[0]; pos = info[1]; vel = info[2]; cur = info[3]

        self.current_servo_data.header.stamp = self.get_clock().now().to_msg()
        self.current_servo_data.name = names
        self.current_servo_data.position = pos
        self.current_servo_data.velocity = vel
        self.current_servo_data.effort = cur

        self.current_servo_data_publisher.publish(self.current_servo_data)
        
        if self.demand_servo_positions is None:
            self.demand_servo_positions = {}
            for i, name in enumerate(names):
                self.demand_servo_positions[name] = pos[i]

        # Update robot model based on motor readings
        robot_joint_positions, joint_state_msg = self.hand_regulator.servo_pos_to_robot_joint_pos(self.current_servo_data)
        joint_state_msg_sim = self.hand_regulator.real_est_to_sim(robot_joint_positions)

        # Publish estimated position
        joint_state_msg.header.stamp = self.get_clock().now().to_msg()
        self.est_joint_states_publisher.publish(joint_state_msg)

        # Publish estimated position used to move the rviz simulation
        joint_state_msg_sim.header.stamp = self.get_clock().now().to_msg()
        self.est_joint_states_sim_publisher.publish(joint_state_msg_sim)

        # Publish posititions
        demand_with_decay = self.motor_regulator.apply_decay(self.demand_servo_positions)
        self.motor_regulator.write_position(demand_with_decay, is_sim = self.is_sim)

    def hand_servo_demand_callback(self, msg: JointState):
        if self.demand_servo_positions is None:
            return
        
        for demand_name, demand_value in zip(msg.name, msg.position):
            if demand_name in list(self.demand_servo_positions.keys()):
                self.demand_servo_positions[demand_name] = demand_value
        
    def hand_joint_demand_callback(self, msg: JointState):
        if self.demand_servo_positions is None:
            return
        
        joint_dict = dict(zip(list(msg.name), list(msg.position)))
        servo_pos = self.hand_regulator.hand_pos_to_servo_pos(joint_dict)

        for demand_name, demand_value in servo_pos.items():
            if demand_name in list(self.demand_servo_positions.keys()):
                self.demand_servo_positions[demand_name] = demand_value
        
    def wrist_joint_demand_callback(self, msg: JointState):
        if self.demand_servo_positions is None:
            return
        
        joint_demand = {}
        for name, pos in zip(msg.name, msg.position):
            joint_demand[name] = pos

        pitch_limited, yaw_limited, _ = self.hand_regulator.limit_pitch_yaw(joint_demand["Wrist_Pitch"], joint_demand["Wrist_Yaw"])

        thumb_side, pinky_side = self.hand_regulator.pitch_yaw_to_wrist_servo_pos(pitch_limited, yaw_limited)
        
        self.demand_servo_positions["Wrist_Thumb_Side"] = thumb_side
        self.demand_servo_positions["Wrist_Pinky_Side"] = pinky_side

    def vsa_demand_callback(self, msg: Float64):
        if self.demand_servo_positions is None:
            return

        vsa_servo1, vsa_servo2 = self.hand_regulator.vsa_demand_to_servo_demand(msg.data)

        self.demand_servo_positions["VSA1"] = vsa_servo1
        self.demand_servo_positions["VSA2"] = vsa_servo2
            
def main(args=None):
    rclpy.init(args=args)

    adapt_hand_driver_node = AdaptHandDriverNode()

    rclpy.spin(adapt_hand_driver_node)

    adapt_hand_driver_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

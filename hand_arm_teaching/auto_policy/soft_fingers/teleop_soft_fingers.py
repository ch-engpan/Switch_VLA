from soft_fingers.avp_readout import AVP, HandVisualizer
import time
import sys, os
import numpy as np
import matplotlib.pyplot as plt
from soft_fingers.three_finger_model import SoftGripperSimulator
from soft_fingers.finger_motor_controller import DynamixelController

# --- HELPER FUNCTIONS ---
def get_unit_vector(p1, p2):
    """Calculates the directional unit vector pointing from p1 to p2."""
    v = p2 - p1
    norm = np.linalg.norm(v)
    if norm < 1e-6: # Prevent division by zero
        return v
    return v / norm

def get_vector_norm(p1, p2):
    """Calculates the distance between p1 and p2."""
    v = p2 - p1
    return np.linalg.norm(v)


class Teleoperator:
    def __init__(self, vision_pro, gripper_simulator, robo_controller, real_robot=False, sim_robot=True):
        self.vision_pro = vision_pro
        self.real_robot = real_robot
        self.sim_robot = sim_robot
        self.env_sim = gripper_simulator
        self.gripper_real = robo_controller
        
        # Scale factors
        self.scale_factors = {
            "Thumb_TIP_r_1": 9.0,  # to pinky
            "Thumb_TIP_r_2": 14.0,
            "Index_TIP_r_1": 10.0, # to thumb
            "Index_TIP_r_2": 8.0,
            "Pinky_TIP_r_1": 19.0,
            "Pinky_TIP_r_2": 13.0, # to thumb
        }
        
        self.three_finger_idx = ["Thumb_TIP_r", "Index_TIP_r", "Pinky_TIP_r"]
        
        # State variables
        self.initial_positions = {}
        self.axes = {}
        self.last_valid_action = [0.0] * 6
        
        # Hardware/Sim placeholders
        self.visualizer = None


    def initialize(self):
        """Connects to AVP, Sim, and Robot, and performs zero-position calibration."""
        if self.sim_robot:
            self.visualizer = HandVisualizer()
            plt.ion()
        if self.real_robot:
            self.gripper_real.init_motors()
            
        time.sleep(1.0)
        input("Press Enter to set initial hand tracking zero positions...")
        self._calibrate_avp()

    def _calibrate_avp(self):
        """Internal method to grab the initial frame and set reference axes."""
        while True:
            self.vision_pro.get_frame()
            if self.vision_pro.latest and all(key in self.vision_pro.latest for key in self.three_finger_idx):
                for key in self.three_finger_idx:
                    print(key, " ", self.vision_pro.latest[key])
                    self.initial_positions[key] = np.array(self.vision_pro.latest[key][0])
                break
            time.sleep(0.01)

        print("Initial zero positions acquired. Ready for teleoperation.")

        finger_0 = self.initial_positions["Thumb_TIP_r"]
        finger_1 = self.initial_positions["Index_TIP_r"]
        finger_2 = self.initial_positions["Pinky_TIP_r"]

        self.axes = {
            "Thumb_TIP_r": (get_unit_vector(finger_0, finger_2), get_unit_vector(finger_0, finger_1)),
            "Index_TIP_r": (get_unit_vector(finger_1, finger_0), get_unit_vector(finger_1, finger_2)),
            "Pinky_TIP_r": (get_unit_vector(finger_2, finger_1), get_unit_vector(finger_2, finger_0))
        }

    def get_action_from_avp(self):
        """Reads the AVP frame and computes the 6-DoF action demand."""
        self.vision_pro.get_frame()
        
        if not self.vision_pro.latest:
            return None # No frame data
        if self.sim_robot:
            self.visualizer.update(self.vision_pro.latest)

        current_positions = {}
        for key in self.three_finger_idx:
            if key in self.vision_pro.latest:
                current_positions[key] = np.array(self.vision_pro.latest[key][0])
            else:
                return None # Lost tracking of a finger

        actions = []
        for finger in self.three_finger_idx:
            delta = current_positions[finger] - self.initial_positions[finger]
            axis1, axis2 = self.axes[finger]
            
            proj1 = np.dot(delta, axis1)
            proj2 = np.dot(delta, axis2)
            
            act1 = np.clip(proj1 * self.scale_factors[finger+"_1"], 0.0, 1.0)
            act2 = np.clip(proj2 * self.scale_factors[finger+"_2"], 0.0, 1.0)
            actions.append((act1, act2))

        # [Thumb_1, Thumb_2, Index_1, Index_2, Ring_1, Ring_2]
        action_demand = [
            actions[0][0], actions[0][1],
            actions[1][0], actions[1][1],
            actions[2][0], actions[2][1]
        ]
        
        self.last_valid_action = action_demand
        return action_demand

    def step(self, action_demand):
        """
        Takes the action demand, steps the sim and robot, and returns the 4 states.
        """
        # 1. Update Simulator
        if self.sim_robot:
            current_actions_sim = [
                [action_demand[1], action_demand[0]],  # Thumb
                [action_demand[3], action_demand[2]],  # Index
                [action_demand[5], action_demand[4]]   # Ring
            ]
            self.env_sim.update_model(current_actions_sim)

        # 2. Update Real Robot & Return States
        if self.real_robot:
            robo_norm_dem, robo_norm_pos, robo_raw_dem, robo_raw_pos = self.gripper_real.step(action_demand)
            return robo_norm_dem, robo_norm_pos, robo_raw_dem, robo_raw_pos
        else:
            # Fallback if running sim-only
            return action_demand, action_demand, None, None

    def shutdown(self):
        """Safely closes connections and loosens the robot."""
        print("\nShutting down teleoperation...")
        if self.sim_robot:
            plt.ioff()
            plt.show()
        if self.real_robot and self.gripper_real:
            self.gripper_real.loosen_tendons()
            self.gripper_real.set_torque(False)
            self.gripper_real.disconnect()


# --- USAGE EXAMPLE ---
if __name__ == "__main__":
    import threading # NEW: Standard python threading, no sudo required!
    import traceback

    vision_pro = AVP(ip="192.168.0.100")
    gripper_real = DynamixelController(dxl_ids=[1, 2, 3, 4, 5, 6])
    simulator = SoftGripperSimulator(L=100.0, R=30.0, tilt_angle_deg=30.0)
    
    teleop = Teleoperator(vision_pro, simulator, gripper_real, real_robot=True, sim_robot=False)
    
    # --- Shared state for the thread ---
    teleop_active = False

    # --- Background listener function ---
    def listen_for_toggle():
        global teleop_active
        while True:
            try:
                # This pauses this specific thread until you press Enter
                input() 
                teleop_active = not teleop_active
                state_str = "ACTIVE (Following AVP)" if teleop_active else "FROZEN (Holding Position)"
                print(f"\n>>> Teleoperation State: {state_str} <<<\n")
            except EOFError:
                break

    try:
        teleop.initialize()

        current_action_demand = [0.0] * 6 
        
        print("\n" + "="*45)
        print("READY! Press the ENTER key to Start/Stop teleoperation.")
        print("="*45 + "\n")
        
        # Start the listener thread in the background
        toggle_thread = threading.Thread(target=listen_for_toggle, daemon=True)
        toggle_thread.start()
        
        while True:
            # --- 1. Get demand from the human ---
            new_action_demand = teleop.get_action_from_avp()
            
            if new_action_demand is None:
                time.sleep(0.01)
                continue
                
            # --- 2. Determine which command to send ---
            # teleop_active = True
            if teleop_active:
                current_action_demand = new_action_demand
                
            # --- 3. Input the demand to the system and get states back ---
            norm_dem, norm_pos, raw_dem, raw_pos = teleop.step(current_action_demand)
            
            time.sleep(0.01) 
            
    except KeyboardInterrupt:
        print("\nTeleoperation stopped by user.")
    except Exception as e:
        print(f"\n[!] CRASH DETECTED: {e}")
        traceback.print_exc()
    finally:
        teleop.shutdown()
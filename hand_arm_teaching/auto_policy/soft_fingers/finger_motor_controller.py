import os
import numpy as np
import time
from dynamixel_sdk import *

class DynamixelController:
    def __init__(self, dxl_ids=[1, 2, 3, 4, 5, 6], device_name='/dev/ttyUSB0', baudrate=1000000):
        # Configuration
        self.dxl_ids = dxl_ids
        self.protocol_version = 2.0
        self.device_name = device_name
        self.baudrate = baudrate
        
        # Control Table Addresses
        self.ADDR_TORQUE_ENABLE = 64
        self.ADDR_GOAL_POSITION = 116
        self.LEN_GOAL_POSITION = 4
        
        # NEW: Added Present Position address and length for reading
        self.ADDR_PRESENT_POSITION = 132
        self.LEN_PRESENT_POSITION = 4
        
        # Initialize Handlers
        self.portHandler = PortHandler(self.device_name)
        self.packetHandler = PacketHandler(self.protocol_version)
        self.groupSyncWrite = GroupSyncWrite(self.portHandler, self.packetHandler, 
                                            self.ADDR_GOAL_POSITION, self.LEN_GOAL_POSITION)
        
        # NEW: Initialize GroupSyncRead handler
        self.groupSyncRead = GroupSyncRead(self.portHandler, self.packetHandler, 
                                           self.ADDR_PRESENT_POSITION, self.LEN_PRESENT_POSITION)

        # Mapping: [Value for 0.0 (Large/Tension), Value for 1.0 (Small/Slack)]
        # Indices match the order of self.dxl_ids
        self.action_ranges = [
            [2780, 1780],  # id1
            [2820, 1820],  # id2
            [3220, 2220],  # id3
            [3100, 2100],  # id4
            [3350, 2350],  # id5
            [2730, 1730],  # id6
        ]

        # self.action_ranges = [
        #     [2850, 1850],  # id1
        #     [2950, 1950],  # id2
        #     [3300, 2300],  # id3
        #     [3100, 2100],  # id4
        #     [3350, 2350],  # id5
        #     [2900, 1900],  # id6
        # ]


    def init_motors(self):
        while not self.connect():
            print("Waiting for real robot to connect...")
            time.sleep(1)
        self.set_torque(True)
        self.loosen_tendons() # Sets them to 4000

    def connect(self):
        if not self.portHandler.openPort(): return False
        if not self.portHandler.setBaudRate(self.baudrate): return False
        print(f"Connected to {self.device_name} | IDs: {self.dxl_ids}")
        return True

    def set_torque(self, enable=True):
        value = 1 if enable else 0
        for dxl_id in self.dxl_ids:
            self.packetHandler.write1ByteTxRx(self.portHandler, dxl_id, self.ADDR_TORQUE_ENABLE, value)

    def loosen_tendons(self):
        release_pos = [range_pair[0] + 20 for range_pair in self.action_ranges]
        print(f"Moving all motors to {release_pos} to loosen tendons...")
        self.sync_move(release_pos)
        time.sleep(1.0)

    def map_normalized_to_raw(self, normalized_inputs):
        """Maps [0, 1] -> [RangeMax, RangeMin] with clipping."""
        inputs = np.clip(normalized_inputs, 0.0, 1.0)
        raw_positions = []
        for i, val in enumerate(inputs):
            max_val, min_val = self.action_ranges[i]
            raw_val = max_val - (val * (max_val - min_val))
            raw_positions.append(int(raw_val))
        return raw_positions

    # NEW: Inverse mapping function
    def map_raw_to_normalized(self, raw_positions):
        """Maps [RangeMax, RangeMin] -> [0, 1] with clipping."""
        normalized = []
        for i, raw_val in enumerate(raw_positions):
            max_val, min_val = self.action_ranges[i]
            # Reverse the math: val = (max - raw) / (max - min)
            val = (max_val - raw_val) / (max_val - min_val)
            normalized.append(float(np.clip(val, 0.0, 1.0)))
        return normalized

    # NEW: Function to read raw motor positions
    def get_raw_positions(self):
        """Reads the current present position of all motors."""
        for dxl_id in self.dxl_ids:
            self.groupSyncRead.addParam(dxl_id)
            
        self.groupSyncRead.txRxPacket()
        
        raw_positions = []
        for dxl_id in self.dxl_ids:
            if self.groupSyncRead.isAvailable(dxl_id, self.ADDR_PRESENT_POSITION, self.LEN_PRESENT_POSITION):
                pos = self.groupSyncRead.getData(dxl_id, self.ADDR_PRESENT_POSITION, self.LEN_PRESENT_POSITION)
                # Handle 32-bit signed conversion if negative (just in case)
                if pos > 2147483647: pos -= 4294967296 
                raw_positions.append(pos)
            else:
                raw_positions.append(-1) # Fallback if read fails
                
        self.groupSyncRead.clearParam()
        return raw_positions

    def sync_move(self, positions):
        for dxl_id, pos in zip(self.dxl_ids, positions):
            # make sure pos is an int and within valid range (4050 - min value for that motor)
            min_pos = self.action_ranges[self.dxl_ids.index(dxl_id)][1]
            pos = int(np.clip(pos, min_pos, 4050))
            param_goal = [
                DXL_LOBYTE(DXL_LOWORD(pos)), DXL_HIBYTE(DXL_LOWORD(pos)),
                DXL_LOBYTE(DXL_HIWORD(pos)), DXL_HIBYTE(DXL_HIWORD(pos))
            ]
            self.groupSyncWrite.addParam(dxl_id, param_goal)
        self.groupSyncWrite.txPacket()
        self.groupSyncWrite.clearParam()
        # time.sleep(0.2) # Small delay to allow motors to start moving
    
    def read_states(self):
        """Reads the current raw positions and maps them to normalized values."""
        raw_positions = self.get_raw_positions()
        normalized_positions = self.map_raw_to_normalized(raw_positions)
        print(f"Mapped to normalized: {normalized_positions}")
        return normalized_positions, raw_positions

    # NEW: All-in-one step function that fulfills the prompt's request
    def step(self, normalized_action_demand):
        print(f"Received normalized action demand: {normalized_action_demand}")
        """
        Commands the motors and returns the 4 requested states.
        """
        # 1. Calculate raw demand and command the motors
        raw_action_demand = self.map_normalized_to_raw(normalized_action_demand)
        self.sync_move(raw_action_demand)
        
        # 2. Read the actual physical state of the motors
        raw_motor_position = self.get_raw_positions()

        print(f"Raw motor positions read: {raw_motor_position}")
        
        # 3. Calculate the normalized physical state
        normalized_motor_position = self.map_raw_to_normalized(raw_motor_position)
        
        return (
            list(normalized_action_demand), # Ensure it's a standard list
            normalized_motor_position, 
            raw_action_demand, 
            raw_motor_position
        )

    def disconnect(self):
        self.portHandler.closePort()

# --- Simplified Main ---
if __name__ == "__main__":
    arm = DynamixelController(dxl_ids=[1, 2, 3, 4, 5, 6])

    if arm.connect():
        try:
            arm.set_torque(True)
            arm.loosen_tendons() 

            print("Starting control loop...")

            for i in range(10):
                action_cmd = np.array([0.0] * 6) + (i / 9.0)
                
                # NEW: Capture the 4 return variables
                norm_dem, norm_pos, raw_dem, raw_pos = arm.step(action_cmd)
                
                print(f"--- Step {i+1}/10 ---")
                print(f"Norm Demand: {norm_dem}")
                print(f"Norm Pos   : {norm_pos}")
                print(f"Raw Demand : {raw_dem}")
                print(f"Raw Pos    : {raw_pos}\n")
                
                input("Press Enter to continue...")

            while True:
                # Tensioned state 
                norm_dem, norm_pos, raw_dem, raw_pos = arm.step([0.0] * 6)
                print(f"State: TENSIONED | Raw Pos: {raw_pos}")
                time.sleep(2)
                
                # Slack state 
                norm_dem, norm_pos, raw_dem, raw_pos = arm.step([0.1] * 6)
                print(f"State: SLACK     | Raw Pos: {raw_pos}")
                time.sleep(2)

        except KeyboardInterrupt:
            print("\nStopping...")
        finally:
            arm.loosen_tendons()
            arm.set_torque(False)
            arm.disconnect()
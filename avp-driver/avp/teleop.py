from helper_functions.utility import get_relative_quaternion
from copy import deepcopy as cp
from scipy.spatial.transform import Rotation as R
import numpy as np


def linear_mapping(value, from_1, from_2, to_1, to_2):
        # [from_low, from_high] --(map to)--> hand(to_low, to_high)
        temp = (to_1-to_2)/(from_1-from_2)
        mapped = temp * value + (to_1 - temp * from_1)
        return mapped

def get_single_finger_joint(latest:dict, finger_name, which_hand = "right"):
    if which_hand == "right":
        suffix = "r"
    else:
        suffix = "l"
    base_quat = latest[finger_name + "_Base_" + suffix][1]
    mcp_quat = latest[finger_name + "_MCP_" + suffix][1]
    pip_quat = latest[finger_name + "_PIP_" + suffix][1]
    dip_quat = latest[finger_name + "_DIP_" + suffix][1]

    diff_mcp = get_relative_quaternion(base_quat, mcp_quat).as_euler("zyx", degrees = True)
    diff_pip = get_relative_quaternion(mcp_quat, pip_quat).as_euler("zyx", degrees = True)
    diff_dip = get_relative_quaternion(pip_quat, dip_quat).as_euler("zyx", degrees = True)

    spread_mapping = {"Index":[-20,10], "Middle":[10,-10], "Ring":[2,-10], "Pinky":[10,-20]}
    # print("diff_mcp[1]  ", diff_mcp[1])
    spread = linear_mapping(diff_mcp[1], from_1=spread_mapping[finger_name][0], from_2=spread_mapping[finger_name][1], to_1=0, to_2=1)

    diff_dip[0] *= 2
    # if finger_name == "Index":
    #      print(diff_dip[0])
    return {finger_name + "_MCP_Spread":spread, 
            finger_name + "_MCP": min(diff_mcp[0], 90.0), 
            finger_name + "_PIP": diff_pip[0], 
            finger_name + "_DIP": diff_dip[0]}


def get_finger_joints(latest:dict, which_hand = "right"):
    finger_joints = {}
    for finger_name in ["Index", "Middle", "Ring", "Pinky"]:
        finger_joints = cp(finger_joints | get_single_finger_joint(latest, finger_name, which_hand = which_hand))
        
    return finger_joints

def get_thumb_joints(latest:dict, which_hand = "right"):
    thumb_joints = {}

    if which_hand == "right":
        suffix = "r"
    else:
        suffix = "l"

    # Compute CMC stuff
    thumb_measurement = latest["Thumb_MCP_" + suffix][0] - latest["Thumb_CMC_" + suffix][0]
    
    if which_hand == "left":
        thumb_measurement *= -1 # For the left hand. remove for right hand

    thumb_measurement[2] -= 0.01 # Correction factor based on kinematic location ... need to look this up at some point

    hand_rotate = R.from_euler("z", -15, degrees=True)
    hand_rotate_m = hand_rotate.as_matrix()

    cmc1_rot = R.from_euler("y", 10.5, degrees=True)
    cmc1_rot_m = cmc1_rot.as_matrix()

    # cmc1_aligned: measured point in the frame aligned to CMC1
    hand_aligned = np.matmul(thumb_measurement, hand_rotate_m)
    cmc1_aligned = np.matmul(hand_aligned, cmc1_rot_m)

    # project cmc1_aligned to y-z plane
    cmc1_projected = np.array([0, cmc1_aligned[1], cmc1_aligned[2]])

    # Get angle of CMC1: z as the 'x' axis and -y as the 'y' axis
    cmc1 = np.degrees(np.arctan2(-cmc1_projected[1], cmc1_projected[2]))

    cmc2_rot = R.from_euler("x", cmc1, degrees=True)
    cmc2_rot_m = cmc2_rot.as_matrix()

    cmc2_aligned = np.matmul(cmc1_aligned, cmc2_rot_m)

    # Get angle of CMC2: z as the 'x' axis and -x as the 'y' axis
    cmc2 = np.degrees(np.arctan2(-cmc2_aligned[0], cmc2_aligned[2]))

    # Get MCP / IP joints
    cmc_quat = latest["Thumb_CMC_" + suffix][1]
    mcp_quat = latest["Thumb_MCP_" + suffix][1]
    ip_quat = latest["Thumb_IP_" + suffix][1]

    diff_mcp = get_relative_quaternion(cmc_quat, mcp_quat).as_euler("zyx", degrees = True)
    diff_ip = get_relative_quaternion(mcp_quat, ip_quat).as_euler("zyx", degrees = True)

    # Kai Changes
    # thumb_joints["Thumb_CMC1"] = min(80.0, cmc1 - 30)
    # thumb_joints["Thumb_CMC2"] = cmc2
    # thumb_joints["Thumb_CMC2"] = linear_mapping(cmc2, from_1=0, from_2=60, to_1=0, to_2=70) 
    # thumb_joints["Thumb_MCP"] = diff_mcp[0] + 15

    # Cheng config mapping
    thumb_joints["Thumb_CMC1"] = cmc1 #- 10
    thumb_joints["Thumb_CMC1"] = cmc1 -30 #- 10 Cheng 
    thumb_joints["Thumb_CMC1"]  = linear_mapping(cmc1 -30, from_1=30, from_2=80, to_1=5, to_2=80) 
    # print("Thumb_CMC1 ", thumb_joints["Thumb_CMC1"], cmc1 -30, cmc1)
    thumb_joints["Thumb_CMC2"] = linear_mapping(cmc2, from_1=25, from_2=60, to_1=15, to_2=65) 
    # thumb_joints["Thumb_CMC2"] = cmc2
    # print("Thumb_CMC2 ", thumb_joints["Thumb_CMC2"], cmc2)
    # print("")
    thumb_joints["Thumb_MCP"] = diff_mcp[0]

    thumb_joints["Thumb_IP"] = diff_ip[0] + 15
    return thumb_joints

def get_hand_joints(latest:dict, which_hand = "right"):
    finger_joints = get_finger_joints(latest, which_hand = which_hand)
    thumb_joints = get_thumb_joints(latest, which_hand = which_hand)
    
    return finger_joints | thumb_joints

import rtde_control
import rtde_receive
from scipy.spatial.transform import Rotation as R
from scipy.spatial.transform import Slerp
from copy import deepcopy as cp
import numpy as np

def get_relative_quaternion(q1, q2):
    r1 = R.from_quat(q1)
    r2 = R.from_quat(q2)
            
    return r1.inv() * r2


arm_IP = "192.168.1.10"
ctrl = rtde_control.RTDEControlInterface(arm_IP)
recv = rtde_receive.RTDEReceiveInterface(arm_IP)


# raw_pose = recv.getActualTCPPose()
# raw_rot_m = R.from_rotvec(raw_pose[3:], degrees=False).as_quat()

# print(raw_pose)
# print(raw_rot_m)

start_pose = [0.3217342227294135, 0.3586252037898491, 0.5696016108669475, -0.97180592259031, 0.7540903917741335, 0.3713307478389446]
start_pose_quat = [-0.45316103, 0.3516385, 0.17315456, 0.80063284]
start_pose_quat_minus = [0.45316103, -0.3516385, -0.17315456, -0.80063284]

print(start_pose_quat, start_pose_quat_minus)

rot = R.from_quat(start_pose_quat).as_rotvec()
rot_minus = R.from_quat(start_pose_quat_minus).as_rotvec()

print(rot, rot_minus)

q_rel = get_relative_quaternion(start_pose_quat, start_pose_quat_minus)

print(q_rel.as_quat())
print(q_rel.as_rotvec())

slerp = Slerp([0, 1], R.from_quat([start_pose_quat, start_pose_quat_minus]))
target_R = slerp([0.5])
target_hand_orientation = target_R.as_quat()[0]

print(target_hand_orientation)
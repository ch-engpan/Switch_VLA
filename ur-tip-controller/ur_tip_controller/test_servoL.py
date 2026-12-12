import rtde_control
import rtde_receive
from helper_functions.utility import Key
from copy import deepcopy as cp
import time
from scipy.spatial.transform import Rotation as R
import numpy as np

key = Key()

arm_IP = "192.168.1.20"
arm_IP = "192.168.125.3"
ctrl = rtde_control.RTDEControlInterface(arm_IP)
recv = rtde_receive.RTDEReceiveInterface(arm_IP)

raw_pose = cp(recv.getActualTCPPose())
curr_pose = cp(recv.getActualTCPPose())
test_base_rot = True
base_rot = 45

def rot_pose(base_rot, tip_pose):
    base_rot_m = R.from_euler("z", base_rot, degrees=True).as_matrix() 
    trans = np.matmul(base_rot_m, tip_pose[:3])
    raw_rot_m = R.from_rotvec(tip_pose[3:], degrees=False).as_matrix()
    # print ("base_rot_m" , base_rot_m, "tip_pose[:3] ", tip_pose[:3])
    quat_m = np.matmul(base_rot_m, raw_rot_m)
    # print ("base_rot_m" , base_rot_m, "raw_rot_m ", raw_rot_m)
    rot = R.from_matrix(quat_m).as_rotvec()
    # print("quat_m ", quat_m, "rot ", rot)
    return list(trans) + list(rot)


# while 1:
#     time1 = time.time()
#     raw_pose = cp(recv.getActualTCPPose())
#     print("time freq" , 1/ (time.time() - time1))
    

while 1:
    if test_base_rot:
        curr_pose = rot_pose(base_rot , raw_pose)
    # print("raw_pose ", raw_pose)
    # print("curr_pose ", curr_pose)

    if key.keyPress == "w":
        curr_pose[1] += 0.001
    elif key.keyPress == "s":
        curr_pose[1] -= 0.001
    
    if key.keyPress == "d":
        curr_pose[0] += 0.001
    elif key.keyPress == "a":
        curr_pose[0] -= 0.001
    # time.sleep(0.05)
    # print("curr_pose+", curr_pose)
    if test_base_rot:
        # reverse back
        curr_pose = rot_pose(-1 * base_rot , curr_pose)
    # print("curr_pose cvt", curr_pose)
    # print("")
    raw_pose = curr_pose



    velocity = 0.1; acceleration = 0.1; dt_temp = 1.0/500; lookahead_time = 0.1; gain = 300
    t_start = recv.initPeriod()
    ctrl.servoL(curr_pose, velocity, acceleration, dt_temp, lookahead_time, gain)
    ctrl.waitPeriod(t_start)

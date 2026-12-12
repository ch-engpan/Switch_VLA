from helper_functions.hand_regulator import HandRegulator

hr = HandRegulator()
pitch, yaw = hr.wrist_motor_pos_to_pitch_yaw(50, 0)

pitch += 0.5
yaw += 0.5

left, right = hr.pitch_yaw_to_wrist_motor_pos(pitch, yaw)

print(pitch, yaw)
print(left, right)
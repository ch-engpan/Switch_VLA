from dynamixel_controller import DynamixelController, BaseModel
     
print("Attempt to connect to dynamixels on motor block.")

motor_list = []
for i in range(12):
    motor_list.append(BaseModel(i))

controller = DynamixelController("/dev/ttyUSB0", motor_list, baudrate=2000000, latency_time=10)
controller.activate_controller()
controller.torque_on()

result_info = controller.read_info_with_unit(pwm_unit="percent", angle_unit="deg", current_unit="mA", retry=False, fast_read=False)
pos = result_info[0]

for i in range(12):
    print("Dynamixel" + str(i) + ":  " + str(pos[i]))
import json, os
from copy import deepcopy as cp
import rclpy
from rclpy.node import Node
from .motor_regulator import MotorRegulator
from .utility import y_n_prompt, get_robot_id

class MotorCalibrationNode(Node):

    def __init__(self):
        super().__init__('motor_calibration_node')
        self.get_logger().info('Starting motor calibration node')

        # Get configuration ID
        id = get_robot_id("../robot_config")

        # Get motor config file
        dir_path =  os.path.dirname(os.path.realpath(__file__))  
        self.motor_config_file = dir_path + "/../robot_config/" + id + "/motor.config.json"
        self.motor_config = json.load(open(self.motor_config_file))

        # Get which motors
        self.calib_config_file = dir_path + "/../robot_config/" + id + "/calib.config.json"
        self.calib_config = json.load(open(self.calib_config_file))

        # Class instances
        self.motor_regulator = MotorRegulator()

        # Setup dynamixels
        is_success = self.motor_regulator.init_dynamixels(location=["all"], torque_on=True, check_limits = False)
        if is_success == False:
            rclpy.shutdown()

        self.calibration()

    def calibration(self):
        calib_motors = "\n\n"
        for motion_name, do_calib in self.calib_config.items():
            if do_calib == 1:
                calib_motors += (motion_name + "\n")

        if calib_motors == "":
            self.get_logger().info("No motors were selected")
            raise SystemExit    

        self.get_logger().info("You would like to calibrate:")
        self.get_logger().info(calib_motors)

        if y_n_prompt("Is this correct? (y/n)"):
            # Read dynamixels
            pos = self.motor_regulator.read_dynamixel_info(return_treated=False)

            new_config = cp(self.motor_config)

            for dynamixel, data in self.motor_config.items():
                for motion_name, do_calib in self.calib_config.items():
                    if do_calib == 1 and motion_name == data["motion_name"]:
                        new_pos = int(pos[motion_name])

                        self.get_logger().info("Updating " + motion_name + " from " + str(new_config[dynamixel]["zero_angle"]) + " to " + str(new_pos))

                        new_config[dynamixel]["zero_angle"] = new_pos

                        break

            json_object = json.dumps(new_config, indent=4)
            with open(self.motor_config_file, "w") as outfile:
                outfile.write(json_object)

        raise SystemExit

def main(args=None):
    rclpy.init(args=args)

    node = MotorCalibrationNode()
    try:
        rclpy.spin(node)
    except SystemExit:
        rclpy.logging.get_logger("Quitting").info("Done")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

import os, sys, json, time
from copy import deepcopy as cp
# from rclpy.logging import get_logger
from .utility import get_robot_id

sys.path.append(os.path.join(os.path.dirname(__file__), "../dynamixel"))
from dynamixel_controller import DynamixelController, BaseModel

class MotorRegulator:
    def __init__(self) -> None:
        # Get configuration ID
        id = get_robot_id("../robot_config")

        dir_path = os.path.dirname(os.path.realpath(__file__))        

        json_file = dir_path + "/../robot_config/" + id + "/motor.config.json"
        self.config = json.load(open(json_file))
        
        self.all_motion_names = []
        for value in self.config.values():
            self.all_motion_names.append(value["motion_name"])

        # self.logger = get_logger('motor regulator')

    def __get_motor_config(self, dynamixel_name):
            zero_angle = self.config[dynamixel_name]["zero_angle"]
            if self.config[dynamixel_name]["direction"] == "cw":
                direction = -1
            else:
                direction = 1
            limits = self.config[dynamixel_name]["angle_limit"]
            radius = self.config[dynamixel_name]["radius"]
            decay = self.config[dynamixel_name]["decay"]

            return zero_angle, direction, limits, radius, decay
    
    def get_motor_properties_from_motion_name(self, motion_name):
        for key, value in self.config.items():
            if value["motion_name"] == motion_name:
                zero_angle, direction, limits, radius, decay = self.__get_motor_config(key)
                break

        return zero_angle, direction, limits, radius, decay

    def get_empty_motor_pos_dict(self):
        motor_pos_dict = {}
        for value in self.config.values():
            motor_pos_dict[value["motion_name"]] = 0

        return motor_pos_dict
    
    def get_default_motor_setting(self):
        default_current_mA_setting = {}
        default_profile_velocity_deg_setting = {}

        for value in self.config.values():
            default_current_mA_setting[value["motion_name"]] = value["default_current_mA"]
            default_profile_velocity_deg_setting[value["motion_name"]] = value["default_speed_deg"]
        
        return default_current_mA_setting, default_profile_velocity_deg_setting
        
    def correct_motor_limits(self, demands:dict):
        limit_applied_demand = cp(demands)
        for motion_name, demand in demands.items():
            _, _, limits, _, _ = self.get_motor_properties_from_motion_name(motion_name)

            if demand < limits[0]:
                limit_applied_demand[motion_name] = float(cp(limits[0]))
            
            if demand > limits[1]:
                limit_applied_demand[motion_name] = float(cp(limits[1]))

        return limit_applied_demand
    
    def treated_to_raw_motor_pos(self, treated: dict):
        raw = {}
        for motion_name in treated.keys():
            treated_angle = treated[motion_name]
            zero_angle, direction, _, _, _ = self.get_motor_properties_from_motion_name(motion_name)

            raw[motion_name] = (treated_angle * direction) + zero_angle

        return raw

    def raw_motor_pos_vel_to_treated(self, raw_pos: dict, raw_vel: dict):
        treated_pos = {}
        treated_vel = {}
        for motion_name in raw_pos.keys():
            zero_angle, direction, _, _, _ = self.get_motor_properties_from_motion_name(motion_name)

            treated_pos[motion_name] = (raw_pos[motion_name] - zero_angle) * direction
            treated_vel[motion_name] = raw_vel[motion_name] * direction

        return treated_pos, treated_vel
    
    def init_dynamixels(self, port="/dev/ttyUSB0", baudrate=2000000, latency=10, location = ["all"], is_sim = False, torque_on = True, check_limits = True):
        motor_list = []
        self.active_motions = []
        self.active_location = location
        default_curent_preset, default_profile_vel_preset = self.get_default_motor_setting()

        for value in self.config.values():

            if ("all" in location) or (value["location"] in location):
                motor_list.append(BaseModel(value["ID"]))
                self.active_motions.append(value["motion_name"])

        if is_sim:
            self.sim_servo_pos = {}
            for motion in self.active_motions:
                self.sim_servo_pos[motion] = 0.0
        else:
            activate_success = False
            for _ in range(10):
                try:
                    self.ctrl = DynamixelController(port, motor_list, baudrate=baudrate, latency_time=latency)
                    self.ctrl.activate_controller()
                    activate_success = True
                    break
                except:
                    print("Wait and try again.")
                    time.sleep(0.5)
            
            if activate_success == False:
                sys.exit()

            self.ctrl.torque_off()
            self.ctrl.set_operating_mode_all("current_based_position_control")
            
            if torque_on:
                self.ctrl.torque_on()

            default_currents = []
            default_profile_vels = []
            for name in self.active_motions:
                default_currents.append(default_curent_preset[name])
                default_profile_vels.append(default_profile_vel_preset[name])

            self.ctrl.set_goal_current_mA(default_currents)
            self.ctrl.set_profile_velocity_deg(default_profile_vels)

        if check_limits:
            self.read_dynamixel_info(is_sim=is_sim)
            
            soft_lim = 10
            exceed = []
            initial_demand = {}
            for motion_name, demand in self.current_treated_servo_data["position"].items():
                _, _, limits, _, _ = self.get_motor_properties_from_motion_name(motion_name)

                initial_demand[motion_name] = demand

                if demand < limits[0]:
                    exceed.append([motion_name, limits[0], demand, demand < limits[0] - soft_lim])
                
                if demand > limits[1]:
                    exceed.append([motion_name, limits[1], demand, demand > limits[1] + soft_lim])

            if len(exceed) > 0:
                is_hard_limit = False
                for info in exceed:
                    if info[3]:
                        # self.logger.error("LIMIT EXCEED: Motion:" + info[0] + "  Limit:" + str(info[1]) + "  Current pos:" + str(round(info[2], 2)))
                        is_hard_limit = True
                    else:
                        # self.logger.info("Soft limit: Motion:" + info[0] + "  Limit:" + str(info[1]) + "  Current pos:" + str(round(info[2], 2)))
                        initial_demand[info[0]] = info[1]
                        

                if is_hard_limit:
                    # self.logger.error("HARD Limits are exceeded in the motions shown above. Reset and reboot.")
                    return False
                else:
                    # self.logger.info("Writing motor positions to be within the limits")
                    self.ctrl.set_profile_velocity_deg([20] * len(self.active_motions))
                    self.write_position(initial_demand)

                    time.sleep(1)
                    self.ctrl.set_profile_velocity_deg(default_profile_vels)
    
            # self.logger.info("All motors initialized within limits")
            return True

    def read_dynamixel_info(self, is_sim = False, return_treated = True):
        if is_sim:
            pos = {}; vel = {}; cur = {}
            for motion in self.active_motions:
                pos[motion] = cp(self.sim_servo_pos[motion])
                vel[motion] = 0.0
                cur[motion] = 0.0

            self.current_treated_servo_data = {"position":pos, "velocity":vel, "current":cur}

            return self.active_motions, list(pos.values()), list(vel.values()), list(cur.values())
        
        else:
            try:
                result_info = self.ctrl.read_info_with_unit(pwm_unit="percent", angle_unit="deg", current_unit="mA", retry=False, fast_read=False)
            except:
                # self.logger.error("Motor communication error - exception thrown but continuing")
                return None


            raw_pos = {}; raw_vel = {}; raw_current = {}
            for motion_count, motion in enumerate(self.active_motions):
                raw_pos[motion] = result_info[0][motion_count]
                raw_vel[motion] = result_info[1][motion_count]
                raw_current[motion] = result_info[2][motion_count]

            treated_pos, treated_vel = self.raw_motor_pos_vel_to_treated(raw_pos, raw_vel)

            if return_treated:
                self.current_treated_servo_data = {"position":treated_pos, "velocity":treated_vel, "current":raw_current}
                return (self.active_motions, list(treated_pos.values()), list(treated_vel.values()), list(raw_current.values()))
            else:
                return raw_pos

    def apply_decay(self, demand):
        demand_with_decay = cp(demand)
        limited_demand = self.correct_motor_limits(demand)
        for motion_name in self.current_treated_servo_data["position"].keys():
            _, _, _, _, decay = self.get_motor_properties_from_motion_name(motion_name)
            demand_with_decay[motion_name] = decay * self.current_treated_servo_data["position"][motion_name] + (1-decay) * limited_demand[motion_name]

        return demand_with_decay
    
    def write_position(self, demand, is_sim = False):
        servo_demand = self.correct_motor_limits(demand)

        if is_sim:
            for motion in self.active_motions:
                self.sim_servo_pos[motion] = cp(servo_demand[motion])

        else:
            motor_demand = self.treated_to_raw_motor_pos(servo_demand)

            positions = []
            for motion in self.active_motions:
                positions.append(motor_demand[motion])
            
            self.ctrl.set_goal_position_deg(positions)

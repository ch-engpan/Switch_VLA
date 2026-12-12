# Install minimal dependencies (`torch`, `transformers`, `timm`, `tokenizers`, ...)
# > pip install -r https://raw.githubusercontent.com/openvla/openvla/main/requirements-min.txt
from transformers import AutoModelForVision2Seq, AutoProcessor, BitsAndBytesConfig
from PIL import Image

import torch
import argparse

# from prismatic.models.load import load_vla
import cv2
import numpy as np
import json
from prismatic.vla.action_tokenizer import ActionTokenizer
import time



class openVLA_hand():
    def __init__(self, model_version, model_version_list=None, load_model=True):
        config = define_config(model_version)
        
        self.config = config
        self.grasp_times = 0
        self.target_obj_xy = None
        
        print("\n")
        print("config['model_version']  ", config['model_version'])
        print("config['model_path']  ", config['model_path'])
        print("config['datastatistic_path']  ", config['datastatistic_path'])
        print("config['cache_dir']  ", config['cache_dir'])
        print("\n")
          
        
        if load_model:


            # Read data statistics
            with open(config['datastatistic_path'],"r") as f:
                norm_stats = json.load(f)  

            # Load model
            use_quantization = False
            quantization_config=None  
            if False:
                quantization_config = BitsAndBytesConfig(
                                            load_in_4bit=True,
                                                # llm_int4_threshold=200.0
                                                )
            quantization_config=None
            self.vla = AutoModelForVision2Seq.from_pretrained(
                config['model_path'],

                torch_dtype=torch.bfloat16,
                quantization_config=quantization_config,
                low_cpu_mem_usage=True, 
                trust_remote_code=True,
                # attn_implementation="flash_attention_2",  # [Optional] Requires `flash_attn`
                norm_stats = norm_stats,
                cache_dir=config['cache_dir'],
            )
            if not False:
                self.vla = self.vla.to(self.config['device'])
            print("Model loaded ======================")

            # Load processor
            self.processor = AutoProcessor.from_pretrained(config['model_path'],  trust_remote_code=True)
            print("Processor loaded ======================") 

            # self.vla.to(config['device'])

            # print("self.vla.norm_stats  BEFORE", self.vla.norm_stats)
            # # [Hacky] Load Dataset Statistics from Disk (if passing a path to a fine-tuned model)
            # with open(config['datastatistic_path'], "r") as f:
            #     self.vla.norm_stats = json.load(f)          
            # print("self.vla.norm_stats  AFTER", self.vla.norm_stats)
  
    def prediction(self, image: Image.Image, INSTRUCTION: str = "pick up the banana", proprio=None):

        # lower case
        INSTRUCTION = INSTRUCTION.lower()

        if self.config["model_version"] == "v1_2":
            action_tokenizer = ActionTokenizer(self.processor.tokenizer)
            prompt = f"In: What action should the robot take to {INSTRUCTION}, given the end effector position and orientation {action_tokenizer(proprio[:6])}. The closeness percentage of grasping is {action_tokenizer(proprio[-1:])} \nOut:"
        else:
            prompt = f"In: What action should the robot take to {INSTRUCTION}?\nOut:"

        print("Prompt: ", prompt)
        # Predict Action (7-DoF; un-normalize for BridgeData V2)
        inputs = self.processor(prompt, image).to(self.config['device'], dtype=torch.bfloat16)
     
        action = self.vla.predict_action(**inputs, unnorm_key=self.config['unnorm_key'], do_sample=False)

        # Execute...
        # print("Action: ", action)    
        return action


def define_config(model_version):
    config = {}
    root_path = "/home/robo/Projects/p7_vla/VLA_cluster/"
    vla_folder = model_version
    config['model_path'] = root_path + vla_folder
    config['datastatistic_path'] = root_path + vla_folder + "dataset_statistics.json"
    
    
    config['device'] = "cuda" 
    # config['device'] = "cuda" if torch.cuda.is_available() else "cpu"
    config['unnorm_key'] = "adapthand_dataset"
    config['cache_dir'] = "/home/robo/Projects/p7_vla/cache"
    config["model_version"] = model_version

    return config


if __name__ == "__main__":

    vla_folder = "openvla-7b+adapthand_dataset+b22+lr-2e-05+lora-r32+dropout-0.0--v6_pepper_tape_combImg--25000_chkpt/"

    language_prompt = "pick up the banana"
    proprio = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7,]
    print("\n")

    print("model_path: ", vla_folder)


    image_path = "robot_going.png"
    with Image.open(image_path) as img:
        img = img.convert('RGB')
        img_camera = img.resize((224, 224))
        img_camera = np.asarray(img_camera, dtype=np.uint8)
        img = np.asarray(img, dtype=np.uint8)

    print("\n")

    img_cv = cv2.imread(image_path)
    img_cv = cv2.cvtColor(img_cv, cv2.COLOR_BGR2RGB)
    img_camera_cv = cv2.resize(img_cv, (224, 224))

    def show_diff(_img_camera, _img_camera_cv):
        print("img_camera: ", _img_camera.shape)
        print("---------------------------------")
        print("img_camera_cv: ", _img_camera_cv.shape)
        print("\n")
        diff = _img_camera - _img_camera_cv

        print("diff: ", diff.shape)
        diff_abs = np.abs(diff)


        diff_sum = np.sum(diff_abs)
        diff_mean = np.mean(diff_abs)
        diff_max_abs = np.max(diff_abs)
        diff_min_abs = np.min(diff_abs)
        diff_max = np.max(diff)
        diff_min = np.min(diff)
        print("diff_sum: ", diff_sum)
        print("diff_mean: ", diff_mean)
        print("diff_max_abs: ", diff_max_abs)
        print("diff_min_abs: ", diff_min_abs)
        print("diff_max: ", diff_max)
        print("diff_min: ", diff_min)

        print("first 5 img1: ", _img_camera[:5, :5, :])
        print("first 5 img2: ", _img_camera_cv[:5, :5, :])

        print("first 5 diff: ", diff[:5, :5, :])
        print("first 5 diff_abs: ", diff_abs[:5, :5, :])
        print("\n")

    show_diff(img, img_cv)
    show_diff(img_camera_cv, img_camera)
    show_diff(img_camera, img_camera_cv)
    
    # import matplotlib.pyplot as plt

    # fig = plt.figure(figsize=(20, 20))
    # plt.subplot(2, 2, 1)
    # plt.imshow(img)
    # plt.title("img")

    # plt.subplot(2, 2, 2)
    # plt.imshow(img_cv)
    # plt.title("img_cv")


    # plt.subplot(2, 2, 3)
    # plt.imshow(img_camera)
    # plt.title("img_camera -resized - PIL")

    # plt.subplot(2, 2, 4)
    # plt.imshow(img_camera_cv)
    # plt.title("img_camera_cv -resized - cv2")
    # plt.show()
    

    exit()

    openVLA_model = openVLA_hand(model_version = vla_folder)

   



    for t in range(20):
        print("t: ", t)
        t_pred = time.time()
        action = openVLA_model.prediction(image=img_camera, INSTRUCTION=language_prompt,  proprio=proprio)
        print("action: ", action)
        # time.sleep(1)
        print(f"Time to predict: {time.time() - t_pred}")
        print("\n   ")

    openVLA_model = []
        


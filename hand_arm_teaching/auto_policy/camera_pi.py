import zmq
import numpy as np
import cv2  
import time
import os

# ssh adapt_cam@10.20.30.94
# ssh adapt_cam@10.42.1.181

class CameraSubscriber:

    def __init__(self):
        # Initialize ZMQ
        context = zmq.Context()
        self.socket = context.socket(zmq.SUB)
        self.socket.setsockopt(zmq.CONFLATE, 1)  # Keep only the latest frame
        # self.socket.connect("tcp://10.20.30.94:5555")  # Replace with the Raspberry Pi's IP
        self.socket.connect("tcp://10.42.1.181:5555")  # Replace with the Raspberry Pi's IP
        
        # Subscribe to all topics (use a specific topic if the publisher uses one)
        self.socket.setsockopt_string(zmq.SUBSCRIBE, "")

        print("Subscriber connected, waiting for images...")


    def get_frame(self):
    
        # Receive the images
        for i in range(1):
            images = self.socket.recv_multipart()
            img1_bytes, img2_bytes, img3_bytes = images

        # Deserialize images
        self.img1 = np.frombuffer(img1_bytes, dtype=np.uint8).reshape((240, 320, 3))
        self.img2 = np.frombuffer(img2_bytes, dtype=np.uint8).reshape((240, 320, 3))
        self.img3 = np.frombuffer(img3_bytes, dtype=np.uint8).reshape((240, 320, 3))

        return self.img1, self.img2, self.img3

                

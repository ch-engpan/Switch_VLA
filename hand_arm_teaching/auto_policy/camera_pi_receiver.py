import zmq
import numpy as np
from threading import Thread
import time
import cv2


class Receive_cameras:

    def __init__(self) -> None:
        # Initialize ZMQ
        context = zmq.Context()
        self.socket = context.socket(zmq.SUB)
        # socket.connect("tcp://10.20.30.94:5555")  # Replace with the Raspberry Pi's IP
        self.socket.connect("tcp://10.42.0.181:5555")  # Replace with the Raspberry Pi's IP               ssh adapt_cam@10.42.1.181

        # Subscribe to all topics (use a specific topic if the publisher uses one)
        self.socket.setsockopt_string(zmq.SUBSCRIBE, "")

        
        print("Subscriber connected, waiting for images...")
        
        self._startReadingThread()

        # Initialize images as None
        self.img1 = None
        self.img2 = None
        self.img3 = None

    def _startReadingThread(self):
            self.__thread = Thread(target=self.cam_receive_thread)
            self.__thread.daemon = True
            self.__thread.start()

    def cam_receive_thread(self):
        dt = 0
        count = 0

        while 1:
            try:
                while True:
                    timer = time.time()
                    # print("got image")
                    # Receive the images
                    images = self.socket.recv_multipart()
                    img1_bytes, img2_bytes, img3_bytes = images

                    # Deserialize images
                    self.img1 = np.frombuffer(img1_bytes, dtype=np.uint8).reshape((240, 320, 3))
                    self.img2 = np.frombuffer(img2_bytes, dtype=np.uint8).reshape((240, 320, 3))
                    self.img3 = np.frombuffer(img3_bytes, dtype=np.uint8).reshape((240, 320, 3))

                    dt += round(time.time() - timer, 3)
                    count += 1

                    if count == 10:
                        dt /= 10
                        hz = 1/dt

                        # print("hz = ", round(hz, 3))
                        dt = 0; count = 0

                   
            except KeyboardInterrupt:
                print("\nSubscriber disconnected.")
    
    def get_images(self):
        frame_img_1 = self.img2 # upper
        frame_img_2 = self.img1 # lower middle
        frame_img_3 = self.img3

        frame_img_1 = cv2.rotate(frame_img_1, cv2.ROTATE_180)
        frame_img_2 = cv2.rotate(frame_img_2, cv2.ROTATE_180)
        return frame_img_1, frame_img_2, frame_img_3
            
if __name__ == "__main__":
    
    cam_pi = Receive_cameras()
    
    while 1:
        
        if cam_pi.img1 is not None and cam_pi.img2 is not None and cam_pi.img3 is not None:

            # frame_img_1 = cam_pi.img2 # upper
            # frame_img_2 = cam_pi.img1 # lower middle
            # frame_img_3 = cam_pi.img3

            # frame_img_1 = cv2.rotate(frame_img_1, cv2.ROTATE_180)
            # frame_img_2 = cv2.rotate(frame_img_2, cv2.ROTATE_180)
            frame_img_1, frame_img_2, frame_img_3 = cam_pi.get_images()
            
            # save images
            # cv2.imwrite('img1.jpg', frame_img_1)
            # cv2.imwrite('img2.jpg', frame_img_2)
            # cv2.imwrite('img3.jpg', frame_img_3)
            # print("Images saved.")
            # time.sleep(0.5)


            # resize if needed (must have same height)
            h = min(frame_img_1.shape[0], frame_img_2.shape[0], frame_img_3.shape[0])

            frame_img_1 = cv2.resize(frame_img_1, (int(frame_img_1.shape[1]*h/frame_img_1.shape[0]), h))
            frame_img_2 = cv2.resize(frame_img_2, (int(frame_img_2.shape[1]*h/frame_img_2.shape[0]), h))
            frame_img_3 = cv2.resize(frame_img_3, (int(frame_img_3.shape[1]*h/frame_img_3.shape[0]), h))

            combined = cv2.hconcat([frame_img_1, frame_img_2, frame_img_3])
            cv2.imshow("Camera Views", combined)
            cv2.waitKey(1)
            # save images
            cv2.imwrite('img1.png', frame_img_1)
            cv2.imwrite('img2.png', frame_img_2)
            cv2.imwrite('img3.png', frame_img_3)


        else:
            print("Waiting for images to be received...")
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
        
        # Conflate ensures we always grab the latest frame if the network lags
        self.socket.setsockopt(zmq.CONFLATE, 1)
        self.socket.connect("tcp://10.20.30.94:5555") 

        # Subscribe to all topics
        self.socket.setsockopt_string(zmq.SUBSCRIBE, "")
        
        print("Subscriber connected, waiting for image...")
        
        # Initialize single image as None
        self.img = None
        self._startReadingThread()
        time.sleep(1)

    def _startReadingThread(self):
        self.__thread = Thread(target=self.cam_receive_thread)
        self.__thread.daemon = True
        self.__thread.start()
        time.sleep(1)

    def cam_receive_thread(self):
        dt = 0
        count = 0
        while True:
            try:
                timer = time.time()
                time.sleep(0.01)
                # Receive the single image buffer
                img_bytes = self.socket.recv()

                # Deserialize image (matching the 240x320 resolution from your streamer)
                self.img = np.frombuffer(img_bytes, dtype=np.uint8).reshape((240, 320, 3))

                # FPS / Hz Calculation
                dt += round(time.time() - timer, 3)
                count += 1

                if count == 10:
                    if dt > 0:
                        hz = 1 / (dt / 10)
                        print(f"                                                                                        hz = {round(hz, 3)}")
                    dt = 0
                    count = 0
                
            except Exception as e:
                print(f"Error in receiving thread: {e}")
                time.sleep(0.1)

    def get_images(self):
        if self.img is None:
            return None
            
        # Optional: Rotate 180 as you did in your multi-cam code
        processed_img = cv2.rotate(self.img, cv2.ROTATE_180) # ROTATE_90_CLOCKWISE, ROTATE_180, ROTATE_90_COUNTERCLOCKWISE1
        # processed_img = self.img
        return processed_img
            
if __name__ == "__main__":
    cam_pi = Receive_cameras()
    
    while True:
        frame = cam_pi.get_images()
        
        if frame is not None:
            cv2.imshow("Single Camera View", frame)
            
            # Press 'q' to exit
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
        else:
            print("Waiting for image to be received...")
            time.sleep(0.5)

    cv2.destroyAllWindows()

    

# import zmq
# import numpy as np
# import cv2  
# import time

# # Initialize ZMQ
# context = zmq.Context()
# socket = context.socket(zmq.SUB)
# # CONFLATE ensures we only keep the latest frame in the buffer to prevent lag
# socket.setsockopt(zmq.CONFLATE, 1)
# socket.connect("tcp://10.20.30.94:5555")  # Make sure this is your Pi's current IP

# # Subscribe to all topics
# socket.setsockopt_string(zmq.SUBSCRIBE, "")

# print("Subscriber connected, waiting for images...")

# try:
#     dt = 0
#     count = 0
#     while True:
#         timer = time.time()
        
#         # Receive the single image
#         img_bytes = socket.recv()

#         # Deserialize the image
#         # Note: Shape must exactly match the streamer's (height, width, channels)
#         img = np.frombuffer(img_bytes, dtype=np.uint8).reshape((240, 320, 3))

#         # OpenCV expects BGR format by default, but Picamera2 sends RGB. 
#         # If your colors look weird (e.g., blue faces), uncomment the line below:
#         # img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)

#         # Display image
#         cv2.imshow("Camera Stream", img)

#         # Exit on pressing 'q'
#         if cv2.waitKey(1) & 0xFF == ord('q'):
#             break
        
#         # FPS / Hz Calculation
#         dt += round(time.time() - timer, 3)
#         count += 1

#         if count == 10:
#             if dt > 0:
#                 hz = 1 / (dt / 10)
#                 print(f"hz = {round(hz, 3)}")
#             dt = 0
#             count = 0

# except KeyboardInterrupt:
#     print("\nSubscriber disconnected.")
# finally:
#     socket.close()
#     context.term()
#     cv2.destroyAllWindows()
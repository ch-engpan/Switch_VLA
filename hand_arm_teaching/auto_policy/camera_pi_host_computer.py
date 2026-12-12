import zmq
import numpy as np
import cv2  
import time

# Initialize ZMQ
context = zmq.Context()
socket = context.socket(zmq.SUB)
socket.connect("tcp://10.42.0.181:5555")  # Replace with the Raspberry Pi's IP

# Subscribe to all topics (use a specific topic if the publisher uses one)
socket.setsockopt_string(zmq.SUBSCRIBE, "")

print("Subscriber connected, waiting for images...")

try:
    dt = 0
    count = 0
    while True:
        timer = time.time()
        # Receive the images
        images = socket.recv_multipart()
        img1_bytes, img2_bytes, img3_bytes = images

        # Deserialize images
        img1 = np.frombuffer(img1_bytes, dtype=np.uint8).reshape((240, 320, 3))
        img2 = np.frombuffer(img2_bytes, dtype=np.uint8).reshape((240, 320, 3))
        img3 = np.frombuffer(img3_bytes, dtype=np.uint8).reshape((240, 320, 3))

        # print("got image")
        # Display images (optional)
        cv2.imshow("Image 1", img1)
        cv2.imshow("Image 2", img2)
        cv2.imshow("Image 3", img3)

        # Exit on pressing 'q'
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
        
        dt += round(time.time() - timer, 3)
        count += 1

        if count == 10:
            dt /= 10
            hz = 1/dt

            print("hz = ", round(hz, 3))

            dt = 0; count = 0
except KeyboardInterrupt:
    print("\nSubscriber disconnected.")
finally:
    cv2.destroyAllWindows()

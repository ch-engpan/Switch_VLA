from camera_pi import CameraSubscriber
import time

image_subscriber = CameraSubscriber()


for _ in range(10):
    img1 = CameraSubscriber.img1
    img2 = CameraSubscriber.img2
    img3 = CameraSubscriber.img3
    print("img1 got")


    time.sleep(1)
import cv2
import numpy as np
import time
from PIL import Image
import math
import os


def set_camera(dev_video_id):

    """
    video_id=10
    v4l2-ctl --device /dev/video$video_id --all


    Crop Capability Video Capture:
	Bounds      : Left 0, Top 0, Width 640, Height 480
	Default     : Left 0, Top 0, Width 640, Height 480
	Pixel Aspect: 1/1
Selection Video Capture: crop_default, Left 0, Top 0, Width 640, Height 480, Flags: 
Selection Video Capture: crop_bounds, Left 0, Top 0, Width 640, Height 480, Flags: 
Streaming Parameters Video Capture:
	Capabilities     : timeperframe
	Frames per second: 30.000 (30/1)
	Read buffers     : 0

User Controls

                     brightness 0x00980900 (int)    : min=0 max=255 step=1 default=128 value=128
                       contrast 0x00980901 (int)    : min=0 max=255 step=1 default=128 value=128
                     saturation 0x00980902 (int)    : min=0 max=255 step=1 default=128 value=128
        white_balance_automatic 0x0098090c (bool)   : default=1 value=1
                           gain 0x00980913 (int)    : min=0 max=255 step=1 default=0 value=0
           power_line_frequency 0x00980918 (menu)   : min=0 max=2 default=2 value=2 (60 Hz)
				0: Disabled
				1: 50 Hz
				2: 60 Hz
      white_balance_temperature 0x0098091a (int)    : min=2000 max=7500 step=10 default=4000 value=4000 flags=inactive
                      sharpness 0x0098091b (int)    : min=0 max=255 step=1 default=128 value=128
         backlight_compensation 0x0098091c (int)    : min=0 max=1 step=1 default=1 value=0

Camera Controls

                  auto_exposure 0x009a0901 (menu)   : min=0 max=3 default=3 value=3 (Aperture Priority Mode)
				1: Manual Mode
				3: Aperture Priority Mode
         exposure_time_absolute 0x009a0902 (int)    : min=3 max=2047 step=1 default=250 value=250 flags=inactive
     exposure_dynamic_framerate 0x009a0903 (bool)   : default=0 value=1
                   pan_absolute 0x009a0908 (int)    : min=-36000 max=36000 step=3600 default=0 value=0
                  tilt_absolute 0x009a0909 (int)    : min=-36000 max=36000 step=3600 default=0 value=0
                 focus_absolute 0x009a090a (int)    : min=0 max=255 step=5 default=0 value=0 flags=inactive
     focus_automatic_continuous 0x009a090c (bool)   : default=1 value=1
                  zoom_absolute 0x009a090d (int)    : min=100 max=500 step=1 default=100 value=100
                      led1_mode 0x0a046d05 (menu)   : min=0 max=3 default=0 value=3 (Auto)
				0: Off
				1: On
				2: Blink
				3: Auto
                 led1_frequency 0x0a046d06 (int)    : min=0 max=255 step=1 default=0 value=0


    """

    

    commands = [
        # Set the video format to 640x480 resolution
        ("v4l2-ctl --device /dev/video" + str(dev_video_id) + " --set-fmt-video=width=640,height=480,pixelformat=MJPG"),
        
        # Set the frame rate to 30 FPS
        ("v4l2-ctl --device /dev/video" + str(dev_video_id) + " --set-parm=30"),
        
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=brightness=128"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=contrast=128"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=saturation=128"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=white_balance_automatic=0"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=gain=0"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=power_line_frequency=2"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=white_balance_temperature=4000"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=sharpness=128"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=backlight_compensation=0"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=auto_exposure=1"),
        # ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=exposure_time_absolute="+str(exposure_time)),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=exposure_dynamic_framerate=0"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=pan_absolute=0"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=tilt_absolute=0"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=focus_absolute=0"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=focus_automatic_continuous=0"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=zoom_absolute=100"),
        # ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=led1_mode=0"),
        # ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=led1_frequency=0"),
    ]

    for c in commands:
        os.system(c)

def set_manual_exposure(dev_video_id, exposure_time=300):
    commands = [
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=auto_exposure=1"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=exposure_time_absolute="+str(exposure_time)),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=gain=0"),
    ]

    for c in commands: 
        os.system(c)


def show_camera_properties(dev_video_id):
    commands = [
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --get-ctrl=auto_exposure"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --get-ctrl=exposure_time_absolute"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --get-ctrl=white_balance_temperature"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --get-ctrl=gain"),

    ]

    for c in commands: 
        os.system(c)


def modify_img(frame):
    # frame = cv2.resize(frame, (224, 224))
    resized_img = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
    # resized_img_array = np.asarray(resized_img, dtype=np.uint8)

    return resized_img


if __name__ == "__main__":

    thirdPersonCamera = True
    if thirdPersonCamera:
        # set up the primary camera
        camera_id = 4
        set_manual_exposure(camera_id)
        set_camera(camera_id)
        cap = cv2.VideoCapture(camera_id)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        # clear the buffer
        for i in range(10):
            ret, frame = cap.read()
        
        while 1:
            for _ in range(2):
                ret, frame = cap.read()

            frame_filename = "imag_third" + ".png"
            cv2.imwrite(frame_filename, frame)
            time.sleep(0.5)

        


    camear_id = 3
    # camera_expousure = 300
    set_manual_exposure(camear_id,)
    set_camera(camear_id)
    show_camera_properties(camear_id)
    cap = cv2.VideoCapture(camear_id)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    # cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)  # This turns off auto exposure, use 0.75 if using older OpenCV versions
    # cap.set(cv2.CAP_PROP_GAIN, 0)
    # cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1) # manual mode
    # cap.set(cv2.CAP_PROP_EXPOSURE, math.log2(exposure_sec))         # Negative values are used for manual exposure; adjust as needed.

    # Set the gain value
    # Use a value between 0 and 100 (may vary depending on the camera)


    print(cap.get(cv2.CAP_PROP_EXPOSURE))
    print(cap.get(cv2.CAP_PROP_GAIN))

    # cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 240) 
    # cap.set(cv2.CAP_PROP_EXPOSURE, -4) 
    # cap.set(cv2.CV_CAP_PROP_BUFFERSIZE, 3)
    for _ in range(10):
        ret, frame = cap.read()


    time.sleep(2)
    print("Camera is open xxxxxxxxxxx ")

    while True:
        t1 = time.time()
        # set_manual_exposure(camear_id, camera_expousure)
        print(" set exposure time.time() - t1 ", time.time() - t1)


        for _ in range(2):
            # set_manual_exposure(camear_id, camera_expousure)
            ret, frame = cap.read()

        
        print(cap.get(cv2.CAP_PROP_EXPOSURE))
        print(cap.get(cv2.CAP_PROP_GAIN))
        show_camera_properties(camear_id)

            
        print(f"Time to read 10 frames: {time.time() - t1}")
            
            # time.sleep(1)

            # 
        img_camera = modify_img(frame)
        
        # cv2.imshow("frame", frame)
        # cv2.waitKey(1)
        
        if ret:
            img_camera = modify_img(frame)
            img_camera.show()
            print("Frame")
            # save
            img_camera.save("camera_image_wrist.png")
        else:
            print("No frame")

        time.sleep(1)

        
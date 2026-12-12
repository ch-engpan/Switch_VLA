import cv2
import numpy as np
import os


def set_camera_wrist(dev_video_id):
    
    """
    Selection Video Capture: crop_default, Left 0, Top 0, Width 640, Height 360, Flags: 
    Selection Video Capture: crop_bounds, Left 0, Top 0, Width 640, Height 360, Flags: 
    Streaming Parameters Video Capture:
        Capabilities     : timeperframe
        Frames per second: 30.000 (30/1)
        Read buffers     : 0

    User Controls

                        brightness 0x00980900 (int)    : min=0 max=255 step=1 default=128 value=128
                        contrast 0x00980901 (int)    : min=0 max=255 step=1 default=128 value=128
                        saturation 0x00980902 (int)    : min=0 max=255 step=1 default=128 value=128
            white_balance_automatic 0x0098090c (bool)   : default=1 value=0
                            gain 0x00980913 (int)    : min=0 max=255 step=1 default=0 value=30
            power_line_frequency 0x00980918 (menu)   : min=0 max=2 default=2 value=2 (60 Hz)
                    0: Disabled
                    1: 50 Hz
                    2: 60 Hz
        white_balance_temperature 0x0098091a (int)    : min=2000 max=7500 step=1 default=4000 value=4000
                        sharpness 0x0098091b (int)    : min=0 max=255 step=1 default=128 value=128
            backlight_compensation 0x0098091c (int)    : min=0 max=1 step=1 default=0 value=0

    Camera Controls

                    auto_exposure 0x009a0901 (menu)   : min=0 max=3 default=3 value=1 (Manual Mode)
                    1: Manual Mode
                    3: Aperture Priority Mode
            exposure_time_absolute 0x009a0902 (int)    : min=3 max=2047 step=1 default=250 value=156
        exposure_dynamic_framerate 0x009a0903 (bool)   : default=0 value=0
                    pan_absolute 0x009a0908 (int)    : min=-36000 max=36000 step=3600 default=0 value=0
                    tilt_absolute 0x009a0909 (int)    : min=-36000 max=36000 step=3600 default=0 value=0
                    focus_absolute 0x009a090a (int)    : min=0 max=255 step=5 default=0 value=0
        focus_automatic_continuous 0x009a090c (bool)   : default=1 value=0
                    zoom_absolute 0x009a090d (int)    : min=100 max=400 step=1 default=100 value=100
                        led1_mode 0x0a046d05 (menu)   : min=0 max=3 default=0 value=0 (Off)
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
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=gain=30"),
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
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=led1_mode=0"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=led1_frequency=0"),
    ]

    for c in commands:
        os.system(c)

def set_manual_exposure_wrist(dev_video_id, exposure_time=156):
    commands = [
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=auto_exposure=1"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=exposure_time_absolute="+str(exposure_time)),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=gain=50"),
    ]

    for c in commands: 
        os.system(c)



def mask1(image):
    # Convert the image to the HSV color space
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

    # Define thresholds to filter out black, white, and gray
    lower_bound = np.array([0, 50, 50])   # Lower bound for color detection
    upper_bound = np.array([179, 255, 255]) # Upper bound for color detection

    # Create a mask for colors within the specified range
    mask = cv2.inRange(hsv, lower_bound, upper_bound)

    return mask


# Function to perform segmentation and find the closest object to the center
def find_closest_object_center(image):

    mask = mask1(image)

    # Perform morphological operations to remove small objects like wires
    kernel = np.ones((5, 5), np.uint8)
    # Erode to remove small noise
    mask = cv2.erode(mask, kernel, iterations=2)
    # Dilate to restore the objects
    mask = cv2.dilate(mask, kernel, iterations=2)

    # Find contours of the objects
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    if not contours:
        print("No objects found!")
        return None, None, None
    else:
        min_area = 1000
        # delete small contours
        contours = [contour for contour in contours if cv2.contourArea(contour) > min_area]
        print(f"Number of objects found: {len(contours)}")

    # Get the image center
    image_center = (image.shape[1] // 2, image.shape[0] // 2)
    print("Image center: ", image_center)

    min_distance = float('inf')
    closest_object_center = None
    closest_contour = None

    for contour in contours:
        # Calculate the moments of the contour
        M = cv2.moments(contour)
 
        if M["m00"] != 0:
            # Calculate the center of the object
            cX = int(M["m10"] / M["m00"])
            cY = int(M["m01"] / M["m00"])

            # Calculate the distance to the image center
            distance = np.sqrt((cX - image_center[0])**2 + (cY - image_center[1])**2)

            # Draw the contour and center point
            cv2.drawContours(image, [contour], -1, (255, 0, 0), 2)
            cv2.circle(image, (cX, cY), 5, (255, 0, 0), -1)

            # Check if this object is the closest to the center
            if distance < min_distance:
                min_distance = distance
                closest_object_center = (cX, cY)
                closest_contour = contour

    # Highlight the closest object with a different color
    if closest_contour is not None:
        cv2.drawContours(image, [closest_contour], -1, (0, 255, 0), 3)
        cv2.circle(image, closest_object_center, 7, (0, 255, 0), -1)
        cv2.circle(image, image_center, 7, (0, 0, 255), -1)

    return closest_object_center, image_center, image



if __name__ == "__main__":

    camera_id = 2
    set_camera_wrist(camera_id)
    set_manual_exposure_wrist(camera_id)
    
    cap = cv2.VideoCapture(camera_id)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    for _ in range(5):
        set_manual_exposure_wrist(camera_id)
        _, image = cap.read()
        set_manual_exposure_wrist(camera_id)
    # save oringal image
    cv2.imwrite("original_image2.jpg", image)

    # read image
    # image = cv2.imread("original_image2.jpg")

    # Find the closest object's center and get the processed image
    closest_center, image_center, processed_image = find_closest_object_center(image)
    print("relative position: ", closest_center[0] - image_center[0], closest_center[1] - image_center[1])

    if closest_center:
        print(f"Closest object center: {closest_center}")

        # Display the processed image
        cv2.imshow("Segmented Objects with Closest Object Highlighted", processed_image)
        cv2.waitKey(0)
        cv2.destroyAllWindows()
    else:
        print("No objects found!")
    

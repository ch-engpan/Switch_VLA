import cv2
import numpy as np
import os

# Load the image

# folder_path = "/home/robo/AdaptHand_traj/Demons_2024-8-13/sponge_r_y/20240813-165115/"
# image = folder_path + "images/image_10.png"
# image = cv2.imread(image)

def set_camera_top(dev_video_id):
    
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

def set_manual_exposure_top(dev_video_id, exposure_time=156):
    commands = [
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=auto_exposure=1"),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=exposure_time_absolute="+str(exposure_time)),
        ("v4l2-ctl --device /dev/video"+str(dev_video_id)+" --set-ctrl=gain=50"),
    ]

    for c in commands: 
        os.system(c)


def seg_rgb_obj(image):

    # Convert the image to HSV color space
    hsv_image = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

    # Define the color ranges for red, yellow, and green in HSV
    # Red has two ranges in HSV color space
    lower_red1 = np.array([0, 120, 70])
    upper_red1 = np.array([10, 255, 255])
    lower_red2 = np.array([170, 120, 70])
    upper_red2 = np.array([180, 255, 255])

    # Yellow color range
    lower_yellow = np.array([20, 100, 100])
    upper_yellow = np.array([30, 255, 255])

    # Green color range
    lower_green = np.array([40, 40, 40])
    upper_green = np.array([80, 255, 255])

    # Create masks for red, yellow, and green and do 
    mask_red1 = cv2.inRange(hsv_image, lower_red1, upper_red1)
    mask_red2 = cv2.inRange(hsv_image, lower_red2, upper_red2)
    mask_red = cv2.bitwise_or(mask_red1, mask_red2)

    mask_yellow = cv2.inRange(hsv_image, lower_yellow, upper_yellow)
    mask_green = cv2.inRange(hsv_image, lower_green, upper_green)

    # Combine the masks
    combined_mask = cv2.bitwise_or(mask_red, mask_yellow)
    combined_mask = cv2.bitwise_or(combined_mask, mask_green)

    # Apply morphological operations to filter out small objects
    kernel = np.ones((5, 5), np.uint8)  # You can adjust the size of the kernel
    combined_mask = cv2.erode(combined_mask, kernel, iterations=1)
    combined_mask = cv2.dilate(combined_mask, kernel, iterations=1)

    # Find contours in the combined mask
    contours, _ = cv2.findContours(combined_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    # Prepare a list to store bounding box center positions and colors
    bounding_box_info = []

    # Function to determine the color based on the mask
    def get_color_label(x, y):
        if mask_red[y, x] > 0:
            return 'Red'
        elif mask_yellow[y, x] > 0:
            return 'Yellow'
        elif mask_green[y, x] > 0:
            return 'Green'
        return 'Unknown'

    min_area = 2000  # Adjust this value as needed

    # Draw bounding boxes around the detected contours and store their positions and colors
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        area = w * h
        
        if area >= min_area:  # Only consider objects larger than the specified area
            center_x, center_y = x + w // 2, y + h // 2  # Calculate center position
            color_label = get_color_label(center_x, center_y)  # Determine the color label
            cv2.rectangle(image, (x, y), (x+w, y+h), (0, 255, 0), 2)  # Draw green bounding box
            cv2.circle(image, (center_x, center_y), 5, (0, 255, 0), -1)  # Draw red center point
            bounding_box_info.append((center_x, center_y, color_label, (x, y, x+w, y+h)))  # Store center position, color, and bounding box coordinates


    # # Output the bounding box center positions and color labels
    # for idx, info in enumerate(bounding_box_info):
    #     print(f"Object {idx + 1}: Center = ({info[0]}, {info[1]}), Color = {info[2]}")
    
    return bounding_box_info, image

def get_green_center(image):
    bounding_box_info, _ = seg_rgb_obj(image)
    for info in bounding_box_info:
        if info[2] == 'Green':
            return [info[0], info[1]]
    return None

# Function to validate the number of objects for each color
def validate_object_counts(bounding_box_info):
    red_count = sum(1 for info in bounding_box_info if info[2] == 'Red')
    yellow_count = sum(1 for info in bounding_box_info if info[2] == 'Yellow')
    green_count = sum(1 for info in bounding_box_info if info[2] == 'Green')

    if red_count != 1 or yellow_count != 1 or green_count != 1:
        return False
        raise ValueError(f"Error: Expected 1 Red, 1 Yellow, and 1 Green object, but found {red_count} Red, {yellow_count} Yellow, and {green_count} Green.")
    else:
        return True


# Function to find the non-green object closest to the green object
def find_closest_non_green_object(bounding_box_info_dic):
    green_center = None
    non_green_objects = []
    
    keys = list(bounding_box_info_dic.keys())
    # Identify green object and other objects

    for key in keys:
        if key == 'Green':
            green_center = (bounding_box_info_dic[key][0], bounding_box_info_dic[key][1])
        else:
            print(key)
            print(bounding_box_info_dic[key])
            print(bounding_box_info_dic)
            non_green_objects.append([bounding_box_info_dic[key][0], bounding_box_info_dic[key][1], key])

    
    # If no green object found or no non-green objects, return None
    if green_center is None or not non_green_objects:
        return None
    
    # Calculate the closest non-green object
    min_distance = float('inf')
    
    for obj in non_green_objects:
        non_green_center = (obj[0], obj[1])
        distance = np.sqrt((non_green_center[0] - green_center[0])**2 + (non_green_center[1] - green_center[1])**2)
        
        if distance < min_distance:
            min_distance = distance
            closest_object_center = (obj[0], obj[1]) 
            closest_object_color = obj[2]
    return closest_object_center, closest_object_color


if __name__ == "__main__":

    camera_id = 4
    set_camera_top(camera_id)
    set_manual_exposure_top(camera_id)
    
    cap = cv2.VideoCapture(camera_id)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    for _ in range(5):
        set_manual_exposure_top(camera_id)
        _, image = cap.read()
        set_manual_exposure_top(camera_id)

    seg_info_dic = {"Red": [], "Yellow": [], "Green": []}

    seg_info, image = seg_rgb_obj(image)
    # Validate the object counts

    if validate_object_counts(seg_info):
        for info in seg_info:
            seg_info_dic[info[2]] = (info[0], info[1])
    # else:
    #     raise ValueError("Error: Invalid object counts.")
    print(seg_info_dic)
    print(seg_info)
    

    cv2.imshow('Detected Red, Yellow, and Green Objects', image)
    cv2.waitKey(0)
    cv2.destroyAllWindows()
 

    # Find the closest non-green object
    closest_object_center, closest_object_color = find_closest_non_green_object(seg_info_dic)
    print(f"Closest non-green object: Center = {closest_object_center}, Color = {closest_object_color}")
    print(f"relative distance: {closest_object_center[0] - seg_info_dic['Green'][0], closest_object_center[1] - seg_info_dic['Green'][1]}")
    # Display the result
    

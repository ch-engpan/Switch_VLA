import cv2
import numpy as np
from top_camera import set_camera_top, set_manual_exposure_top


# Function to detect non-black/white objects by color segmentation
def mask1(image):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

    # Define multiple color ranges
    color_ranges = [
        (np.array([0, 50, 50]), np.array([10, 255, 255])),   # Red range 1
        (np.array([170, 50, 50]), np.array([180, 255, 255])), # Red range 2
        (np.array([20, 50, 50]), np.array([30, 255, 255])),   # Yellow range
        (np.array([35, 50, 50]), np.array([85, 255, 255])),   # Green range
        (np.array([90, 50, 50]), np.array([130, 255, 255])),  # Blue range
        # Add more color ranges if needed
    ]
    
    mask = np.zeros_like(hsv[:,:,0])  # Initialize a black mask

    # Create a mask for each color range and combine them
    for (lower_bound, upper_bound) in color_ranges:
        mask = cv2.bitwise_or(mask, create_color_mask(hsv, lower_bound, upper_bound))
    
    return mask

def create_color_mask(hsv, lower_bound, upper_bound):
    mask = cv2.inRange(hsv, lower_bound, upper_bound)
    return mask

# Function to perform segmentation and find the closest object to the center
def find_closest_object_center(image):

    mask = mask1(image)

    # Perform morphological operations to remove small objects
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.erode(mask, kernel, iterations=2)
    mask = cv2.dilate(mask, kernel, iterations=2)

    # Use connected components to further separate overlapping objects
    num_labels, labels_im = cv2.connectedComponents(mask)
    
    contours = []
    for label in range(1, num_labels):  # Skip background (label 0)
        label_mask = np.zeros(mask.shape, dtype=np.uint8)
        label_mask[labels_im == label] = 255
        
        # Find contours for the current label
        label_contours, _ = cv2.findContours(label_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours.extend(label_contours)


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

    return closest_object_center, image_center, image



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
    # save oringal image
    cv2.imwrite("original_image2.jpg", image)

    # # read image
    # image = cv2.imread("original_image.jpg")

    # Find the closest object's center and get the processed image
    closest_center, processed_image, contours = find_closest_object_center(image)

    if closest_center:
        print(f"Closest object center: {closest_center}")

        # Display the processed image
        cv2.imshow("Segmented Objects with Closest Object Highlighted", processed_image)
        cv2.waitKey(0)
        cv2.destroyAllWindows()
    else:
        print("No objects found!")
    



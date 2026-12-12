from scipy.spatial.transform import Rotation as R
from avp_stream import VisionProStreamer
import matplotlib.pyplot as plt
import numpy as np

class HandVisualizer:
    def __init__(self):
        # Enable interactive mode for real-time plotting
        plt.ion()
        # Make the figure wider to accommodate two plots side-by-side
        self.fig = plt.figure(figsize=(12, 6)) 
        
        # 121 means: 1 row, 2 columns, subplot 1 (Left)
        self.ax1 = self.fig.add_subplot(121, projection='3d')
        # 122 means: 1 row, 2 columns, subplot 2 (Right)
        self.ax2 = self.fig.add_subplot(122, projection='3d')
        
        # Define the skeleton connections
        self.bones = [
            ("wrist_r", "Base_r"), ("Base_r", "Thumb_CMC_r"), ("Thumb_CMC_r", "Thumb_MCP_r"), ("Thumb_MCP_r", "Thumb_IP_r"), ("Thumb_IP_r", "Thumb_TIP_r"),
            ("wrist_r", "Index_Base_r"), ("Index_Base_r", "Index_MCP_r"), ("Index_MCP_r", "Index_PIP_r"), ("Index_PIP_r", "Index_DIP_r"), ("Index_DIP_r", "Index_TIP_r"),
            ("wrist_r", "Middle_Base_r"), ("Middle_Base_r", "Middle_MCP_r"), ("Middle_MCP_r", "Middle_PIP_r"), ("Middle_PIP_r", "Middle_DIP_r"), ("Middle_DIP_r", "Middle_TIP_r"),
            ("wrist_r", "Ring_Base_r"), ("Ring_Base_r", "Ring_MCP_r"), ("Ring_MCP_r", "Ring_PIP_r"), ("Ring_PIP_r", "Ring_DIP_r"), ("Ring_DIP_r", "Ring_TIP_r"),
            ("wrist_r", "Pinky_Base_r"), ("Pinky_Base_r", "Pinky_MCP_r"), ("Pinky_MCP_r", "Pinky_PIP_r"), ("Pinky_PIP_r", "Pinky_DIP_r"), ("Pinky_DIP_r", "Pinky_TIP_r")
        ]
        
        # Define which joints we want to highlight
        self.highlight_targets = ["Thumb_TIP_r", "Index_TIP_r", "Pinky_TIP_r"]

    def update(self, latest_data):
        # Clear both frames
        self.ax1.cla() 
        self.ax2.cla()
        
        points_dict = {}
        x_vals, y_vals, z_vals = [], [], []

        # 1. Extract the 3D translation vectors
        for name, data in latest_data.items():
            if name.endswith("_r"): 
                trans = data[0]     
                points_dict[name] = trans
                x_vals.append(trans[0])
                y_vals.append(trans[1])
                z_vals.append(trans[2])

        if not points_dict:
            return 

        # 2. Plot the base hand on BOTH axes
        for ax in [self.ax1, self.ax2]:
            ax.scatter(x_vals, y_vals, z_vals, c='red', marker='o', s=20)
            
            for start_joint, end_joint in self.bones:
                if start_joint in points_dict and end_joint in points_dict:
                    p1 = points_dict[start_joint]
                    p2 = points_dict[end_joint]
                    ax.plot([p1[0], p2[0]], [p1[1], p2[1]], [p1[2], p2[2]], 'blue', linewidth=2)

            # Standardize axes limits (adjust as needed for your units)
            ax.set_xlim([-0.3, 0.3])
            ax.set_ylim([-0.3, 0.3])
            ax.set_zlim([-0.3, 0.3])
            ax.set_xlabel('X')
            ax.set_ylabel('Y')
            ax.set_zlabel('Z')

        # 3. Add Highlights specifically to the second axis (ax2)
        hx, hy, hz = [], [], []
        for joint in self.highlight_targets:
            if joint in points_dict:
                pos = points_dict[joint]
                hx.append(pos[0])
                hy.append(pos[1])
                hz.append(pos[2])
                
        # Draw the highlights if we found them (using bright green, larger size, and a black edge)
        if hx:
            self.ax2.scatter(hx, hy, hz, c='lime', marker='o', s=100, edgecolors='black', label='Target Tips')
            self.ax2.legend()

        # 4. Set Titles
        self.ax1.set_title('Standard Hand Pose')
        self.ax2.set_title('Highlighted Fingertips')

        # Render
        plt.pause(0.01)

class AVP:
    def __init__(self, ip):
        # avp related
        self.avp = VisionProStreamer(ip = ip, record = True)
        self.latest = {}


    def populate_latest(self, frame_name, data):
        rot_matrix = data[:3,:3]
        trans = data[:3, 3]

        quat = R.as_quat(R.from_matrix(rot_matrix))

        self.latest[frame_name] = [trans, quat]

        # self.latest: dict_keys(['wrist_r', 'Base_r', 'Thumb_CMC_r', 'Thumb_MCP_r', 'Thumb_IP_r', 'Thumb_TIP_r', 'Index_Base_r', 'Index_MCP_r', 'Index_PIP_r', 'Index_DIP_r', 'Index_TIP_r', 'Middle_Base_r', 'Middle_MCP_r', 'Middle_PIP_r', 'Middle_DIP_r', 'Middle_TIP_r', 'Ring_Base_r', 'Ring_MCP_r', 'Ring_PIP_r', 'Ring_DIP_r', 'Ring_TIP_r', 'Pinky_Base_r', 'Pinky_MCP_r', 'Pinky_PIP_r', 'Pinky_DIP_r', 'Pinky_TIP_r'])

    

    def get_frame(self):
        r = self.avp.latest # dict_keys(['left_wrist', 'right_wrist', 'left_fingers', 'right_fingers', 'head', 'left_pinch_distance', 'right_pinch_distance', 'right_wrist_roll', 'left_wrist_roll'])
        # print("r keys:", r.keys())
        # print("r right_fingers:", r["right_fingers"].shape) # (25, 4, 4)


        self.populate_latest("wrist_r", r["right_wrist"][0])
    
        fingers = ["Base", "Thumb_CMC", "Thumb_MCP", "Thumb_IP", "Thumb_TIP",
                   "Index_Base", "Index_MCP", "Index_PIP", "Index_DIP", "Index_TIP",
                   "Middle_Base", "Middle_MCP", "Middle_PIP", "Middle_DIP", "Middle_TIP",
                   "Ring_Base", "Ring_MCP", "Ring_PIP", "Ring_DIP", "Ring_TIP",
                   "Pinky_Base", "Pinky_MCP", "Pinky_PIP", "Pinky_DIP", "Pinky_TIP"]
        
        for i, name in enumerate(fingers):
            if name != "none":
                self.populate_latest(name + "_r", r["right_fingers"][i])

        # add visualization function here    


        
        # self.est_hand_pos = get_hand_joints(self.latest)



    
        # self.wrist_pose = list(self.latest["wrist_r"][0]) + list(self.latest["wrist_r"][1])
         #################################################################

        # print("self.avp.latest:", self.avp.latest)

        # print("self.latest:", self.latest)
        # print("self.est_hand_pos:", self.est_hand_pos)
        # print("wrist_pose:", wrist_pose)

        # print("self.avp.latest keys:", self.avp.latest.keys())
        # print("self.latest:", self.latest.keys())
        # print("self.est_hand_pos:", self.est_hand_pos.keys())


def get_unit_vector(p1, p2):
    """Calculates the directional unit vector pointing from p1 to p2."""
    v = p2 - p1
    norm = np.linalg.norm(v)
    if norm < 1e-6: # Prevent division by zero
        return v
    return v / norm



if __name__ == "__main__":
    # vision_pro = AVP(ip = "172.20.10.4")
    vision_pro = AVP(ip = "192.168.0.100")

    # change the ip address to 'adapt-rpi.local' when using a raspberry pi on USB gadget mode
    # if running on localhost use '127.0.0.1'
    # client = AdaptClient(ip = '172.20.10.12')
    visualizer = HandVisualizer()
    while 1:
        vision_pro.get_frame()
        visualizer.update(vision_pro.latest)

        
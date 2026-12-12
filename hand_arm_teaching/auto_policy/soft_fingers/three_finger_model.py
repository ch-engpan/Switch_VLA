import numpy as np
import matplotlib.pyplot as plt
import time

class SoftGripperSimulator:
    def __init__(self, L=100.0, R=30.0, tilt_angle_deg=30.0, num_points=50, show_action_bar=True):
        """
        Initializes the 3D Soft Gripper Simulator.
        """
        self.L = L
        self.R = R
        self.kappa_max = np.pi / (1.2 * self.L)
        self.tilt_angle = np.radians(tilt_angle_deg)
        self.num_points = num_points
        self.show_action_bar = show_action_bar
        
        # Base angles for the 3 fingers: 0, 120, 240 degrees
        self.alpha = np.array([0, 2 * np.pi / 3, 4 * np.pi / 3])
        
        # Base coordinates on the X-Y plane
        self.base_x = self.R * np.cos(self.alpha)
        self.base_y = self.R * np.sin(self.alpha)
        
        # Set up the Matplotlib Figure
        self.fig = plt.figure(figsize=(12, 8))
        
        # --- NEW CODE: Conditional Subplot Setup ---
        if self.show_action_bar:
            self.ax = self.fig.add_subplot(121, projection='3d')
            self.ax_bar = self.fig.add_subplot(122)
            self.bar_labels = ['A1', 'A2', 'A3', 'A4', 'A5', 'A6']
            self.bars = self.ax_bar.bar(self.bar_labels, [0]*6, color=['#FF4C4C', '#FF4C4C', '#4CAF50', '#4CAF50', '#2196F3', '#2196F3'])
            self.ax_bar.set_ylim(0, 1.1)
            self.ax_bar.set_title("Action Inputs (0.0 - 1.0)")
            self.ax_bar.grid(axis='y', linestyle='--', alpha=0.7)
        else:
            self.ax = self.fig.add_subplot(111, projection='3d')
        # -------------------------------------------

        # Store the line objects so we can update them later
        self.lines = []
        self.colors = ['#FF4C4C', '#4CAF50', '#2196F3'] # Red, Green, Blue
        
        # Initialize all 3 fingers in the straight state: [0, 0]
        for i in range(3):
            x, y, z = self._calculate_finger_curve(0.0, 0.0, i)
            line, = self.ax.plot(x, y, z, linewidth=5, color=self.colors[i], label=f'Finger {i+1}')
            self.ax.scatter(self.base_x[i], self.base_y[i], 0, color=self.colors[i], s=100)
            self.lines.append(line)
            
        # Draw the base triangle
        base_triangle_x = np.append(self.base_x, self.base_x[0])
        base_triangle_y = np.append(self.base_y, self.base_y[0])
        base_triangle_z = np.zeros(4)
        self.ax.plot(base_triangle_x, base_triangle_y, base_triangle_z, 'k--', alpha=0.5)
        
        # Setup 3D Axis limits and labels
        limit = self.L * 1.1
        self.ax.set_xlim([-limit, limit])
        self.ax.set_ylim([-limit, limit])
        self.ax.set_zlim([0, limit])
        self.ax.set_xlabel('X Axis')
        self.ax.set_ylabel('Y Axis')
        self.ax.set_zlabel('Z Axis')
        self.ax.set_title('Programmatic Soft Gripper (Action Space)')
        self.ax.legend(loc='upper right')
        
        self.fig.canvas.draw()
        
    def _action_to_pcc(self, a1, a2):
        """Internal helper: Converts [a1, a2] to PCC [u1, u2]."""
        ang1 = 5 * np.pi / 6  # 150 deg
        ang2 = 7 * np.pi / 6  # 210 deg
        
        Vx = a1 * np.cos(ang1) + a2 * np.cos(ang2)
        Vy = a1 * np.sin(ang1) + a2 * np.sin(ang2)
        
        u1 = np.sqrt(Vx**2 + Vy**2)
        
        if u1 < 1e-5:
            return 0.0, 0.5
            
        phi_local = np.arctan2(Vy, Vx)
        if phi_local < 0:
            phi_local += 2 * np.pi
            
        u2 = (phi_local - (5 * np.pi / 6)) / (np.pi / 3)
        u2 = np.clip(u2, 0.0, 1.0)
        
        return u1, u2

    def _calculate_finger_curve(self, a1, a2, index):
        """Internal helper: Computes the 3D coordinates for a single finger."""
        u1, u2 = self._action_to_pcc(a1, a2)
        s = np.linspace(0, self.L, self.num_points)
        
        kappa = u1 * self.kappa_max
        phi_local = (5 * np.pi / 6) + u2 * (np.pi / 3) 
        
        # 1. Local un-tilted frame
        if kappa < 1e-5: 
            x_L, y_L, z_L = np.zeros_like(s), np.zeros_like(s), s
        else:
            x_L = (1 - np.cos(kappa * s)) / kappa * np.cos(phi_local)
            y_L = (1 - np.cos(kappa * s)) / kappa * np.sin(phi_local)
            z_L = np.sin(kappa * s) / kappa
            
        # 2. Outward Tilt (Rotation around local Y)
        x_L_tilted = x_L * np.cos(self.tilt_angle) + z_L * np.sin(self.tilt_angle)
        y_L_tilted = y_L
        z_L_tilted = -x_L * np.sin(self.tilt_angle) + z_L * np.cos(self.tilt_angle)
        
        # 3. Transform to Global Frame
        x = x_L_tilted * np.cos(self.alpha[index]) - y_L_tilted * np.sin(self.alpha[index]) + self.base_x[index]
        y = x_L_tilted * np.sin(self.alpha[index]) + y_L_tilted * np.cos(self.alpha[index]) + self.base_y[index]
        z = z_L_tilted
        
        return x, y, z

    def update_model(self, actions):
        """
        Public API to update the gripper state and bar plot.
        """
        # Flatten actions for the bar plot before scaling
        flattened_actions = np.array(actions).flatten()
        
        # scale action by 0.5 
        scaled_actions = np.array(actions) * 0.5

        for i in range(3):
            a1, a2 = scaled_actions[i][0], scaled_actions[i][1]
            x, y, z = self._calculate_finger_curve(a1, a2, i)
            
            # Update the 3D line data
            self.lines[i].set_data(x, y)
            self.lines[i].set_3d_properties(z)

        # --- NEW CODE: Update Bar Plot ---
        flattened_actions  = np.array([flattened_actions[1], flattened_actions[0], flattened_actions[3], flattened_actions[2], flattened_actions[5], flattened_actions[4]])
        if self.show_action_bar:
            for rect, val in zip(self.bars, flattened_actions):
                rect.set_height(val)
        # ---------------------------------
            
        # Redraw the canvas to show the updated positions
        self.fig.canvas.draw()
        self.fig.canvas.flush_events()


# ==========================================
# CONTROL TEMPLATE (How to use the class)
# ==========================================
if __name__ == "__main__":
    plt.ion()
    
    # Instantiate with the new control variable
    env = SoftGripperSimulator(L=100.0, R=30.0, tilt_angle_deg=30.0, show_action_bar=True)
    
    time.sleep(1.0)
    print("Starting grasp animation...")
    
    steps = 50
    for step in range(steps):
        actuation = step / (float(steps - 1))
        
        # Explicit variables as requested
        action_1, action_2 = actuation, 0.0
        action_3, action_4 = actuation, 0.0
        action_5, action_6 = actuation, 0.0
        
        current_actions = [
            [action_2, action_1],  # Finger 1
            [action_4, action_3],  # Finger 2
            [action_6, action_5]   # Finger 3
        ]
        
        env.update_model(current_actions)
        time.sleep(0.05) 
        
    print("Grasp complete.")
    plt.ioff()
    plt.show()
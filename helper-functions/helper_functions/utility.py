from pynput import keyboard
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation as R

def y_n_prompt(msg):
    prompt = False
    while 1:
        decision = input(msg)
        if decision == "y" or decision == "Y": 
            prompt = True
            break
        elif decision == "n" or decision == "N":
            break
    return prompt

class Key():
    def __init__(self):                
        self.keyPressLatching = None
        self._keyReleaseLatching = None
        self.keyPress = None
        self._start_keyboard_listener()

    def _on_press(self, key):
        try:
            self.keyPressLatching = key.char
            self.keyPress = key.char
            
        except AttributeError:
            self.keyPressLatching = key
            self.keyPress = key
            

    def _on_release(self, key):
        try:
            self._keyReleaseLatching = key.char

            if self._keyReleaseLatching == self.keyPress: 
                self.keyPress = None

        except AttributeError:
            self._keyReleaseLatching = key

            if self._keyReleaseLatching == self.keyPress: 
                self.keyPress = None


    def _start_keyboard_listener(self):  
        listener = keyboard.Listener(on_press=self._on_press, on_release=self._on_release)
        listener.start()
        print("keyboard listener started")
    
def broadcast_tf(base_name, frame_name, position, quaternion, tf_broadcaster:TransformBroadcaster, timestamp):
        t = TransformStamped()
        t.header.stamp = timestamp
        t.header.frame_id = base_name
        t.child_frame_id = frame_name

        t.transform.translation.x = position[0]
        t.transform.translation.y = position[1]
        t.transform.translation.z = position[2]

        t.transform.rotation.x = quaternion[0]
        t.transform.rotation.y = quaternion[1]
        t.transform.rotation.z = quaternion[2]
        t.transform.rotation.w = quaternion[3]

        tf_broadcaster.sendTransform(t)
        
        return t

def get_series_quaternion(q1, q2):
        r1 = R.from_quat(q1)
        r2 = R.from_quat(q2)
                
        r3 = r1 * r2

        return r3.as_quat()

def get_relative_quaternion(q1, q2):
        r1 = R.from_quat(q1)
        r2 = R.from_quat(q2)
                
        return r1.inv() * r2


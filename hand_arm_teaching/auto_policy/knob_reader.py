import serial, time
from threading import Thread

class Knob:
    def __init__(self, port, baudrate):
        self.mcu = serial.Serial(port=port, baudrate=baudrate)
        
        self.thread = Thread(target=self.serial_readline)
        self.thread.daemon = True
        self.thread.start()
        
        self.init_timer = time.time()
        self.angle = None
        self.scaler = 360.0/226.0 # make by rotating for one round, readings equal to 360 degree

    def serial_readline(self):
        while 1:
            try:
                while 1:
                    self.raw = float(self.mcu.readline().decode('utf-8')[:-2])
                    if self.mcu.in_waiting == 0:
                        break
            except:
                pass

            if time.time() - self.init_timer > 1.5:
                self.angle = self.raw * self.scaler 
    

if __name__ == "__main__":
    knob = Knob(port = "/dev/ttyACM0", baudrate = 115200)

    while 1:
        if knob.angle is not None:
            print(knob.angle)
        time.sleep(0.01)
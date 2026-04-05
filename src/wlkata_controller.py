import wlkatapython
import serial
from enum import Enum
import time

class PositionMode(Enum):
    ABSOLUTE = 0
    INCREMENTAL = 1

class Motion(Enum):
    FAST_MOVEMENT = 0
    LINEAR_MOVEMENT = 1

class WlkataRobotController:
    def __init__(self, port="COM7", baudrate=115200, timeout=1):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.serial_conn = None
        self.mirobot = None
        self.connect()
        print("Robot controller initialized.")

    def raw_cmd(self, cmd, wait=2.0):
        """Send raw GCode, drain response."""
        self.serial_conn.reset_input_buffer()
        self.serial_conn.write((cmd + "\r\n").encode())
        time.sleep(wait)
        resp = ""
        while self.serial_conn.in_waiting:
            resp += self.serial_conn.read(self.serial_conn.in_waiting).decode(errors='ignore')
            time.sleep(0.1)
        resp = resp.strip().replace('\n', ' | ')
        print(f"  CMD: {cmd}  →  {resp}")
        return resp

    def connect(self):
        try:
            print(f"Attempting to connect to {self.port}...")
            self.serial_conn = serial.Serial(self.port, self.baudrate, timeout=1)
            time.sleep(1)
            self.serial_conn.reset_input_buffer()
            print(f"Connected to {self.port}")

            # Step 1: Soft reset — clears "Busy" state (same as Studio's %)
            print("  Sending soft reset...")
            self.serial_conn.write(b"%\r\n")
            time.sleep(4)  # wait for firmware to reboot
            self.serial_conn.reset_input_buffer()

            # Step 2: Unlock sequence
            print("  Unlocking arm...")
            self.raw_cmd("$X",    wait=2)
            self.raw_cmd("$21=0", wait=2)
            self.raw_cmd("$X",    wait=2)

            # Step 3: Hand over to wlkatapython
            self.mirobot = wlkatapython.Wlkata_UART()
            self.mirobot.init(self.serial_conn, -1)
            time.sleep(1)

            state = self.mirobot.getState()
            print(f"  State after unlock: '{state}'")
            return True
        except Exception as e:
            print(f"Connection failed: {e}")
            return False

    def disconnect(self):
        if self.serial_conn and self.serial_conn.is_open:
            self.raw_cmd("$21=1", wait=1)
            print("Closing serial connection...")
            self.serial_conn.close()
            self.serial_conn = None
            print("Serial connection closed.")

    def wait_for_completion(self, timeout=30):
        time.sleep(0.5)
        start_time = time.time()
        while True:
            state = self.mirobot.getState()
            if state == "Idle":
                break
            if time.time() - start_time > timeout:
                print("  Timeout waiting for completion.")
                break
            time.sleep(0.5)

    def home(self):
        if self.mirobot:
            print("Sending home command...")
            self.mirobot.homing()
            start = time.time()
            while time.time() - start < 60:
                state = self.mirobot.getState()
                print(f"  Homing state: '{state}'")
                if state == "Idle":
                    print("Homing completed.")
                    return
                time.sleep(1)
            print("Homing timed out.")
        else:
            print("Mirobot not initialized!")

    def set_joint_angles(self, angles, mode=PositionMode.ABSOLUTE):
        if self.mirobot:
            command = [mode.value] + angles
            print(f"Setting joint angles: {angles}")
            self.mirobot.writeangle(*command)
            self.wait_for_completion()
        else:
            print("Mirobot not initialized!")

    def set_coordinates(self, coordinates, motion=Motion.LINEAR_MOVEMENT, mode=PositionMode.ABSOLUTE):
        if self.mirobot:
            command = [motion.value, mode.value] + coordinates
            print(f"Setting coordinates: {coordinates}")
            self.mirobot.writecoordinate(*command)
            self.wait_for_completion()
        else:
            print("Mirobot not initialized!")

    def set_pump(self, state):
        if self.mirobot:
            if state:
                print("Turning pump ON")
                self.mirobot.pump(1)
            else:
                print("Turning pump OFF")
                self.mirobot.pump(0)
            self.wait_for_completion()
        else:
            print("Mirobot not initialized!")

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.disconnect()

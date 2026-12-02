"""ESP32 pan/tilt serial controller and smoothed control logic.

Run directly to check serial connectivity. It sends the neutral command only
after you explicitly pass --send-neutral:
    python servo_controller.py
    python servo_controller.py --send-neutral
"""
import argparse
import time
import serial
from config import (
    SERIAL_PORT, BAUD_RATE, PAN_HOME, TILT_HOME, MIN_PAN, MAX_PAN,
    MIN_TILT, MAX_TILT, PAN_DEAD_ZONE_ENTER, PAN_DEAD_ZONE_EXIT,
    TILT_DEAD_ZONE_ENTER, TILT_DEAD_ZONE_EXIT, GAIN, TILT_GAIN,
    MAX_STEP, MAX_TILT_STEP, PAN_SIGN, TILT_SIGN, KD, KD_TILT,
    MIN_SERVO_CHANGE, EASE, SLEW_PAN, SLEW_TILT
)

def clamp(value, low, high):
    return max(low, min(high, value))

class ServoController:
    def __init__(self, connect=True):
        self.serial = None
        self.last_sent = (None, None)
        self.pan = self.target_pan = float(PAN_HOME)
        self.tilt = self.target_tilt = float(TILT_HOME)
        self.pan_correcting = self.tilt_correcting = False
        if connect:
            print(f"Connecting to servo controller on {SERIAL_PORT}...")
            self.serial = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1, write_timeout=0.1)
            time.sleep(2)
            self.serial.reset_input_buffer()
            print("Serial controller connected. Servo tracking remains OFF.")

    def send(self, pan, tilt):
        pan = int(round(clamp(pan, MIN_PAN, MAX_PAN)))
        tilt = int(round(clamp(tilt, MIN_TILT, MAX_TILT)))
        if (pan, tilt) == self.last_sent:
            return
        if self.serial is None:
            return
        try:
            self.serial.write(f"B,{pan},{tilt}\n".encode("ascii"))
            self.last_sent = (pan, tilt)
        except (serial.SerialTimeoutException, serial.SerialException) as exc:
            print(f"Serial write failed: {exc}")

    def set_home(self):
        self.target_pan, self.target_tilt = float(PAN_HOME), float(TILT_HOME)
        self.pan_correcting = self.tilt_correcting = False

    def update_target(self, error_x, error_y, vx, vy):
        if not self.pan_correcting:
            if abs(error_x) > PAN_DEAD_ZONE_ENTER:
                self.pan_correcting = True
        elif abs(error_x) < PAN_DEAD_ZONE_EXIT:
            self.pan_correcting = False

        if not self.tilt_correcting:
            if abs(error_y) > TILT_DEAD_ZONE_ENTER:
                self.tilt_correcting = True
        elif abs(error_y) < TILT_DEAD_ZONE_EXIT:
            self.tilt_correcting = False

        pan_change = tilt_change = 0.0
        if self.pan_correcting:
            pan_change = clamp(PAN_SIGN * (GAIN * error_x + KD * vx), -MAX_STEP, MAX_STEP)
        if self.tilt_correcting:
            tilt_change = clamp(TILT_SIGN * (TILT_GAIN * error_y + KD_TILT * vy),
                                -MAX_TILT_STEP, MAX_TILT_STEP)
        if abs(pan_change) < MIN_SERVO_CHANGE:
            pan_change = 0.0
        if abs(tilt_change) < MIN_SERVO_CHANGE:
            tilt_change = 0.0
        moved = False
        if pan_change:
            self.target_pan = clamp(self.pan + pan_change, MIN_PAN, MAX_PAN)
            moved = True
        if tilt_change:
            self.target_tilt = clamp(self.tilt + tilt_change, MIN_TILT, MAX_TILT)
            moved = True
        return moved

    def smooth_step(self):
        self.pan += clamp((self.target_pan - self.pan) * EASE, -SLEW_PAN, SLEW_PAN)
        self.tilt += clamp((self.target_tilt - self.tilt) * EASE, -SLEW_TILT, SLEW_TILT)
        if abs(self.target_pan - self.pan) < 0.05:
            self.pan = self.target_pan
        if abs(self.target_tilt - self.tilt) < 0.05:
            self.tilt = self.target_tilt
        self.send(self.pan, self.tilt)

    def close(self):
        if self.serial and self.serial.is_open:
            self.serial.flush()
            self.serial.close()

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--send-neutral", action="store_true",
                        help="explicitly send the neutral position to the servo controller")
    args = parser.parse_args()
    controller = ServoController(connect=True)
    try:
        if args.send_neutral:
            controller.send(PAN_HOME, TILT_HOME)
            print(f"Sent neutral: pan={PAN_HOME}, tilt={TILT_HOME}")
        else:
            print("Serial connection test passed; no servo movement command was sent.")
    finally:
        controller.close()

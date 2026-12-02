"""Kalman smoothing for detected object centre.

Run directly for a synthetic filter test:
    python kalman_tracker.py
"""
import time
import cv2
import numpy as np
from config import PROCESS_NOISE_POS, PROCESS_NOISE_VEL, MEASUREMENT_NOISE, KALMAN_RESET_AFTER

def clamp(value, low, high):
    return max(low, min(high, value))

class KalmanTracker:
    def __init__(self):
        self.filter = cv2.KalmanFilter(4, 2)
        self.filter.measurementMatrix = np.array(
            [[1, 0, 0, 0], [0, 1, 0, 0]], dtype=np.float32)
        self.filter.processNoiseCov = np.diag(
            [PROCESS_NOISE_POS, PROCESS_NOISE_POS,
             PROCESS_NOISE_VEL, PROCESS_NOISE_VEL]).astype(np.float32)
        self.filter.measurementNoiseCov = np.eye(2, dtype=np.float32) * MEASUREMENT_NOISE
        self.filter.errorCovPost = np.eye(4, dtype=np.float32)
        self.transition = np.eye(4, dtype=np.float32)
        self.ready = False
        self.last_ts = None
        self.last_detection_time = 0.0
        self.x = self.y = self.vx = self.vy = 0.0

    def update(self, cx, cy, timestamp=None, now=None):
        ts = time.monotonic() if timestamp is None else timestamp
        now = time.monotonic() if now is None else now
        if self.ready and now - self.last_detection_time > KALMAN_RESET_AFTER:
            self.ready = False
        if not self.ready:
            state = np.array([[cx], [cy], [0.0], [0.0]], dtype=np.float32)
            self.filter.statePre = state.copy()
            self.filter.statePost = state.copy()
            self.ready = True
        else:
            dt = clamp(ts - self.last_ts, 1/60, 0.20)
            self.transition[0, 2] = dt
            self.transition[1, 3] = dt
            self.filter.transitionMatrix = self.transition
            self.filter.predict()
            self.filter.correct(np.array([[cx], [cy]], dtype=np.float32))
        self.last_ts = ts
        state = self.filter.statePost
        self.x, self.y = float(state[0, 0]), float(state[1, 0])
        self.vx, self.vy = float(state[2, 0]), float(state[3, 0])
        self.last_detection_time = now
        return self.x, self.y, self.vx, self.vy

if __name__ == "__main__":
    tracker = KalmanTracker()
    t0 = time.monotonic()
    for i in range(10):
        t = t0 + i * 0.05
        print(tracker.update(100 + i * 4, 80 + i * 2, t, t))

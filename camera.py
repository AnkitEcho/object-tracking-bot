"""ESP32-CAM stream reader and latest-frame buffer.

Run directly for a camera-only preview:
    python camera.py
"""
import threading
import time
import cv2
from config import STREAM_URL

class FrameHub:
    """Thread-safe holder that exposes only the newest camera frame."""
    def __init__(self):
        self.cond = threading.Condition()
        self.frame = None
        self.seq = 0
        self.ts = 0.0

    def put(self, frame, ts=None):
        with self.cond:
            self.frame = frame
            self.seq += 1
            self.ts = time.monotonic() if ts is None else ts
            self.cond.notify_all()

    def wait_new(self, last_seq, timeout=0.1):
        with self.cond:
            if self.seq == last_seq or self.frame is None:
                self.cond.wait(timeout)
            if self.seq == last_seq or self.frame is None:
                return None
            return self.frame, self.seq, self.ts

def open_stream(url=None):
    url = url or STREAM_URL
    if not url:
        raise ValueError("Set CAMERA_IP in config.py before opening the camera.")
    cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap

class Camera:
    def __init__(self, url=None):
        self.url = url or STREAM_URL
        self.hub = FrameHub()
        self._running = False
        self._thread = None
        self._cap = None

    def start(self):
        if self._running:
            return
        self._cap = open_stream(self.url)
        if not self._cap.isOpened():
            self._cap.release()
            raise RuntimeError(f"Cannot open camera stream: {self.url}")
        ok, frame = self._cap.read()
        if not ok:
            self._cap.release()
            raise RuntimeError("Camera stream opened, but no frame arrived.")
        self.hub.put(frame)
        self._running = True
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        return frame

    def _reader(self):
        failures = 0
        while self._running:
            ok, frame = self._cap.read()
            if not ok:
                failures += 1
                if failures > 30:
                    print("Camera stream lost; attempting reconnect...")
                    self._cap.release()
                    time.sleep(0.5)
                    try:
                        self._cap = open_stream(self.url)
                        failures = 0
                    except Exception as exc:
                        print(f"Camera reconnect failed: {exc}")
                        time.sleep(1)
                else:
                    time.sleep(0.02)
                continue
            failures = 0
            self.hub.put(frame)

    def stop(self):
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2)
        if self._cap:
            self._cap.release()

if __name__ == "__main__":
    cam = Camera()
    try:
        cam.start()
        print("Camera preview started. Press Q to close.")
        last = -1
        while True:
            item = cam.hub.wait_new(last, 0.5)
            if item:
                frame, last, _ = item
                cv2.imshow("ESP32-CAM preview", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        cam.stop()
        cv2.destroyAllWindows()

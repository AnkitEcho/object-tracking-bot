"""YOLO detector.

Run directly to test model + camera detection:
    python detector.py
"""
import time
import cv2
import numpy as np
import os
import cv2
import torch
from ultralytics import YOLO
from config import MODEL_PATH, CONFIDENCE, VALID_CLASS_IDS, YOLO_IMAGE_SIZE

DEVICE = 0 if torch.cuda.is_available() else "cpu"
PREDICT_KWARGS = {"device": DEVICE, "verbose": False}
if DEVICE != "cpu":
    PREDICT_KWARGS["half"] = True
    torch.backends.cudnn.benchmark = True
else:
    torch.set_num_threads(max(1, (os.cpu_count() or 4) - 2))
cv2.setNumThreads(1)

class BalloonDetector:
    def __init__(self, model_path=MODEL_PATH):
        print(f"Loading YOLO model on {DEVICE}...")
        self.model = YOLO(model_path)
        self.imgsz = YOLO_IMAGE_SIZE

    def warmup(self, frame):
        h, w = frame.shape[:2]
        self.imgsz = self.imgsz or int(np.ceil(max(h, w) / 32) * 32)
        for _ in range(3):
            self.model.predict(np.zeros((h, w, 3), dtype=np.uint8),
                               imgsz=self.imgsz, **PREDICT_KWARGS)
        print(f"YOLO ready: input size {self.imgsz}")

    def detect(self, frame, frame_seq=-1, timestamp=None):
        t0 = time.perf_counter()
        result = self.model.predict(
            frame, imgsz=self.imgsz, conf=CONFIDENCE,
            classes=VALID_CLASS_IDS, max_det=1, **PREDICT_KWARGS
        )[0]
        infer_ms = (time.perf_counter() - t0) * 1000
        detection = None
        boxes = result.boxes
        if boxes is not None and len(boxes):
            data = boxes.data.cpu().numpy()
            best = data[int(np.argmax(data[:, 4]))]
            x1, y1, x2, y2, conf, cls_id = best.tolist()
            detection = {
                "frame_seq": frame_seq,
                "timestamp": time.monotonic() if timestamp is None else timestamp,
                "center": ((x1 + x2) / 2.0, (y1 + y2) / 2.0),
                "box": (x1, y1, x2, y2),
                "confidence": float(conf),
                "class_id": int(cls_id),
            }
        return detection, infer_ms

if __name__ == "__main__":
    from camera import Camera
    cam = Camera()
    detector = BalloonDetector()
    try:
        first = cam.start()
        detector.warmup(first)
        print("Detection preview started. Press Q to close.")
        last_seq = -1
        while True:
            item = cam.hub.wait_new(last_seq, 0.5)
            if item:
                frame, last_seq, ts = item
                det, ms = detector.detect(frame, last_seq, ts)
                shown = frame.copy()
                if det:
                    x1, y1, x2, y2 = map(int, det["box"])
                    cv2.rectangle(shown, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    cv2.putText(shown, f"Balloon {det['confidence']:.2f} | {ms:.0f}ms",
                                (10, 22), cv2.FONT_HERSHEY_SIMPLEX, .5, (0,255,0), 1)
                cv2.imshow("YOLO detector test", shown)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        cam.stop()
        cv2.destroyAllWindows()

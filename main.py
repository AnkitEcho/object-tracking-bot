"""Main application: camera + YOLO + Kalman + pan/tilt tracking.

Keys:
  M: toggle servo tracking (starts OFF)
  N: stop tracking and return to neutral
  T: toggle software-only throw flag
  Q: quit
"""
import time
import threading
import cv2

from config import (
    MODEL_PATH, DEVICE, LASER_OFFSET_X, LASER_OFFSET_Y,
    MAX_DETECTION_AGE, SERVO_INTERVAL, SETTLE_TIME, SMOOTH_INTERVAL,
    PAN_HOME, TILT_HOME
)
from camera import Camera
from detector import BalloonDetector
from kalman_tracker import KalmanTracker
from servo_controller import ServoController, clamp

def main():
    # Hardware safety: keep servo power disconnected for the first test.
    camera = Camera()
    detector = BalloonDetector(MODEL_PATH)
    servo = None
    running = True
    det_lock = threading.Lock()
    latest_detection = {"value": None, "infer_ms": 0.0}
    servo_tracking = False
    throw_active = False
    last_servo_command_time = 0.0
    last_smooth_time = 0.0
    last_detection_time = 0.0
    last_detection_seq = -1
    last_frame_seq = -1
    last_frame_time = time.monotonic()
    fps = 0.0
    error_x = error_y = 0.0
    kalman = KalmanTracker()

    try:
        first_frame = camera.start()
        h, w = first_frame.shape[:2]
        detector.warmup(first_frame)

        # Connect only after camera/model initialization has succeeded.
        servo = ServoController(connect=True)
        servo.send(PAN_HOME, TILT_HOME)

        def detection_worker():
            nonlocal latest_detection
            seq = -1
            while running:
                item = camera.hub.wait_new(seq, 0.1)
                if item is None:
                    continue
                frame, seq, timestamp = item
                try:
                    det, infer_ms = detector.detect(frame, seq, timestamp)
                    with det_lock:
                        latest_detection = {"value": det, "infer_ms": infer_ms}
                except Exception as exc:
                    print(f"YOLO detection error: {exc}")
                    with det_lock:
                        latest_detection = {"value": None, "infer_ms": 0.0}
                    time.sleep(0.02)

        worker = threading.Thread(target=detection_worker, daemon=True)
        worker.start()

        print("Tracker running. Servo tracking is OFF.")
        print("M=tracking | N=neutral | T=throw flag | Q=quit")
        while True:
            item = camera.hub.wait_new(last_frame_seq, 0.01)
            now = time.monotonic()

            if item is not None:
                raw, last_frame_seq, _ = item
                frame = raw.copy()
                height, width = frame.shape[:2]
                dt = now - last_frame_time
                last_frame_time = now
                if dt > 0:
                    fps = 0.9 * fps + 0.1 * (1.0 / dt)

                laser_cx = width / 2.0 + LASER_OFFSET_X
                laser_cy = height / 2.0 - LASER_OFFSET_Y
                lx = int(clamp(laser_cx, 0, width - 1))
                ly = int(clamp(laser_cy, 0, height - 1))
                red, green, yellow, white = (0,0,255), (0,255,0), (0,255,255), (255,255,255)
                cv2.drawMarker(frame, (lx, ly), red, cv2.MARKER_CROSS, 22, 2)
                cv2.putText(frame, "AIM POINT", (max(5, lx+8), max(18, ly-8)),
                            cv2.FONT_HERSHEY_SIMPLEX, .45, red, 1, cv2.LINE_AA)

                with det_lock:
                    det = latest_detection["value"]
                    infer_ms = latest_detection["infer_ms"]

                det_valid = det is not None and 0 <= now - det["timestamp"] <= MAX_DETECTION_AGE
                if det is not None and det["frame_seq"] != last_detection_seq:
                    last_detection_seq = det["frame_seq"]
                    if det_valid:
                        cx, cy = det["center"]
                        kx, ky, vx, vy = kalman.update(cx, cy, det["timestamp"], now)
                        last_detection_time = now
                        error_x, error_y = kx - laser_cx, ky - laser_cy
                        if (servo_tracking and
                            det["timestamp"] > last_servo_command_time + SETTLE_TIME and
                            now - last_servo_command_time >= SERVO_INTERVAL):
                            if servo.update_target(error_x, error_y, vx, vy):
                                last_servo_command_time = now

                if det_valid:
                    x1, y1, x2, y2 = map(int, det["box"])
                    cx, cy = map(int, det["center"])
                    cv2.rectangle(frame, (x1,y1), (x2,y2), green, 2)
                    cv2.circle(frame, (cx,cy), 5, yellow, -1)
                    if kalman.ready:
                        cv2.circle(frame, (int(kalman.x), int(kalman.y)), 6, red, -1)
                    cv2.putText(frame, f"Balloon {det['confidence']:.2f}",
                                (x1, max(20,y1-10)), cv2.FONT_HERSHEY_SIMPLEX, .5, green, 2)
                    cv2.putText(frame, f"V: ({kalman.vx:.1f}, {kalman.vy:.1f})",
                                (10, 50), cv2.FONT_HERSHEY_SIMPLEX, .6, red, 2)
                    cv2.putText(frame, f"Err: ({error_x:.0f}, {error_y:.0f})px",
                                (10, 75), cv2.FONT_HERSHEY_SIMPLEX, .55, white, 1)

                if servo_tracking and last_detection_time and now-last_detection_time > MAX_DETECTION_AGE:
                    cv2.putText(frame, "STALE/LOST DETECTION - SERVOS HOLD",
                                (10,105), cv2.FONT_HERSHEY_SIMPLEX, .5, red, 2)

                cv2.putText(frame, f"FPS {fps:.1f} | YOLO {infer_ms:.0f}ms",
                            (10,25), cv2.FONT_HERSHEY_SIMPLEX, .5, yellow, 1)
                cv2.putText(frame, f"SERVO TRACKING: {'ON' if servo_tracking else 'OFF'}",
                            (10,height-75), cv2.FONT_HERSHEY_SIMPLEX, .6, white, 2)
                cv2.putText(frame, "N=neutral | T=flag | M=tracking | Q=quit",
                            (10,height-45), cv2.FONT_HERSHEY_SIMPLEX, .45, white, 1)
                cv2.putText(frame, f"Pan={servo.pan:.0f} Tilt={servo.tilt:.0f}",
                            (10,height-15), cv2.FONT_HERSHEY_SIMPLEX, .5, white, 1)
                cv2.imshow("Balloon Tracker - SAFE MODE", frame)

            if now - last_smooth_time >= SMOOTH_INTERVAL:
                last_smooth_time = now
                servo.smooth_step()

            key = cv2.waitKey(1) & 0xFF
            if key != 255:
                key = ord(chr(key).lower())
            if key == ord("t"):
                throw_active = not throw_active
                print(f"Throw flag: {'ON' if throw_active else 'OFF'}")
            elif key == ord("m"):
                servo_tracking = not servo_tracking
                servo.pan_correcting = servo.tilt_correcting = False
                servo.target_pan, servo.target_tilt = servo.pan, servo.tilt
                last_servo_command_time = time.monotonic()
                print(f"Servo tracking: {'ON' if servo_tracking else 'OFF'}")
            elif key == ord("n"):
                servo_tracking = False
                servo.set_home()
                last_servo_command_time = time.monotonic()
                print(f"Returning to neutral: pan={PAN_HOME}, tilt={TILT_HOME}")
            elif key == ord("q"):
                break

    finally:
        running = False
        camera.stop()
        cv2.destroyAllWindows()
        if servo is not None:
            servo.close()
        print("Tracker stopped.")

if __name__ == "__main__":
    main()

# ESP32-CAM Balloon Tracker

## Files

- `main.py`: starts the camera, YOLO detector, Kalman filter, display and pan/tilt control. This is the main program.
- `config.py`: all settings (camera IP, serial port, model path, gains, limits).
- `camera.py`: ESP32-CAM stream reader. Can be run alone to test the camera.
- `detector.py`: YOLO detection module. Can be run alone to test the model against the camera.
- `kalman_tracker.py`: object-position smoothing. Can be run alone with a small synthetic test.
- `servo_controller.py`: serial pan/tilt controller. Can be run alone to test serial connection.

## 1. Configure

Open `config.py` and set:

```python
CAMERA_IP = "YOUR_ESP32_CAM_IP"
SERIAL_PORT = "COM10"  # change to the port used by your servo controller
MODEL_PATH = "best.pt"
```

The stream URL is automatically formed as `http://CAMERA_IP:81/stream`.

Put your trained `best.pt` file in this same folder, or change `MODEL_PATH` to its path.

## 2. Install

Use a virtual environment if possible, then:

```bash
pip install -r requirements.txt
```

Install the PyTorch build appropriate for your machine from the official PyTorch instructions if the default `pip install torch` does not match your CPU/GPU setup.

## 3. Test each part independently

Run these from this folder:

```bash
python camera.py
python detector.py
python kalman_tracker.py
python servo_controller.py
```

- `camera.py`: opens a camera preview. Press Q to close.
- `detector.py`: loads YOLO and draws its detection boxes. Press Q to close.
- `kalman_tracker.py`: runs a synthetic numerical test; it does not need hardware.
- `servo_controller.py`: checks the serial connection but does not move the servos by default. To explicitly send the neutral position, run `python servo_controller.py --send-neutral`.

## 4. Run the complete tracker

```bash
python main.py
```

Keys in the tracker window:

- `M`: enable/disable automatic servo tracking (starts OFF)
- `N`: stop tracking and return to neutral
- `T`: toggle the software-only throw flag
- `Q`: quit

## Safety / first launch

1. Keep servo power disconnected for the first launch.
2. Confirm the camera IP and serial COM port.
3. Run `camera.py`, then `detector.py`, before running `main.py`.
4. `M` is required to enable automatic servo tracking.
5. Test servo direction with small movements and keep the mechanism clear.
6. The `T` key only changes a software flag. It does not activate any physical throwing mechanism.

## Important

This is a modular reorganization of the supplied tracker. It preserves the supplied control constants and `B,pan,tilt` serial command format. Hardware-specific behavior still depends on your ESP32 servo firmware and wiring.

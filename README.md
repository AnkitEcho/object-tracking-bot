# ESP32-CAM Balloon Tracker

# Circuit Diagram
<img width="1576" height="1600" alt="image" src="https://github.com/user-attachments/assets/937994f6-5f5f-484b-9a2a-a355b31e73e9" />

# Component Assembly
<img width="1080" height="1369" alt="image" src="https://github.com/user-attachments/assets/02a2d93d-b7fb-4cb9-9c30-516ccc72adbc" />

The system consists of an ESP32-CAM module, a separate ESP32 development board, two servo motors for pan-tilt movement, and an external 5V power supply.

### Components Used

- ESP32-CAM module
- ESP32 development board
- 2 × Servo motors
- External regulated 5V DC power supply
- Jumper wires

### Pin Connections

| Component | Pin / Wire | Connection |
|---|---|---|
| Pan Servo | Signal | ESP32 GPIO 25 |
| Tilt Servo | Signal | ESP32 GPIO 26 |
| Both Servos | VCC | External 5V supply (+) |
| Both Servos | GND | Common GND |
| ESP32-CAM | 5V | External 5V supply (+) |
| ESP32-CAM | GND | Common GND |
| ESP32 Controller | GND | Common GND |

### Wiring Instructions

1. **Servo Connections**
   - Connect the signal wire of the first servo (pan) to GPIO 25.
   - Connect the signal wire of the second servo (tilt) to GPIO 26.
   - Connect the power wires of both servos to the external 5V supply.
   - Connect both servo ground wires to the common ground.

2. **ESP32-CAM Connections**
   - Connect the 5V and GND pins of the ESP32-CAM to the external power supply.
   - The ESP32-CAM handles the camera feed and communicates with the tracking system.

3. **ESP32 Controller Connections**
   - Connect GPIO 25 and GPIO 26 to the respective servo signal wires.
   - Connect the controller's GND to the common ground shared by the power supply and ESP32-CAM.

4. **Common Ground**
   - Ensure that the ESP32-CAM, ESP32 controller, external power supply, and both servos share a common ground.

### Important Notes

- Use a regulated 5V supply capable of providing sufficient current for both servos and the ESP32-CAM.
- Do not power the servos directly from the ESP32's 3.3V output.
- Ensure correct power-supply polarity before connecting the circuit.
- Keep the servo power supply separate from the ESP32 board's 3.3V logic supply.

**Note:** GPIO 25 and GPIO 26 are the signal connections specified above. Verify the actual pin assignments and power-supply wiring against your hardware before powering the circuit.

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

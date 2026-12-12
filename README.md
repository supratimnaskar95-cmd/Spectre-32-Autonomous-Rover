# Spectre-32

Spectre-32 is a 4WD autonomous rover built around an ESP32. I designed it to handle both manual Wi-Fi driving and autonomous waypoint navigation by combining GPS data, MPU6050 gyro heading tracking, ultrasonic obstacle scanning, and a lightweight neural network trained in Webots.

The goal of this project was to take a reinforcement learning policy trained in simulation and run it reliably on real ESP32 hardware alongside deterministic safety checks.

## How It Works

The rover operates across multiple modes selectable from a local Wi-Fi dashboard hosted by the ESP32 (`192.168.4.1`):

- **Manual & Speed Control:** Direct driving from a phone or laptop browser with selectable speed presets.
- **Auto Obstacle Avoidance:** Uses an HC-SR04 ultrasonic sensor mounted on an SG90 servo to scan left, center, and right paths, with an 18 cm emergency stop threshold.
- **GPS + MPU6050 Navigation:** Fuses GPS Course-Over-Ground (COG) with MPU6050 Z-axis gyro integration to track heading in real time. Supports *Set Home*, *Go to Target*, and *Return to Home* with a 3.0m goal tolerance (`GOAL_TOLERANCE_M`) and GPS stuck recovery.
- **AI Mode:** Runs an on-device PPO policy (`ai_brain.ino`) trained in Webots R2025a, taking ultrasonic distances and goal angle/distance as inputs to decide steering actions.

## Hardware Components

| Component | Purpose |
| :--- | :--- |
| **ESP32** | Main controller running sensor fusion, motor PWM, AI inference, and the Wi-Fi web server |
| **TB6612FNG** | Dual H-bridge motor driver controlling speed and direction of the four DC motors |
| **GPS Module (UART / Serial2)** | Provides latitude, longitude, satellite fix, and Course-Over-Ground via `TinyGPSPlus` |
| **MPU6050 (I2C)** | Tracks Z-axis yaw for heading fusion and pivot turns, plus pitch/roll for tilt safety |
| **HC-SR04** | Measures obstacle distance in front of the rover in centimeters |
| **SG90 Micro Servo** | Rotates the ultrasonic sensor across left, center, and right angles for path scanning |
| **4WD Chassis & DC Motors** | Differential drive platform for indoor and outdoor testing |

## Project Files

### Firmware (`spectre32-firmware/Spectre-32/`)
The Arduino firmware is split into modular `.ino` tabs so each subsystem can be tuned and debugged independently:

- `Spectre-32.ino` — Main loop, pin definitions, motor drive functions, mode switching, and emergency stop logic.
- `MPU6050.ino` — I2C setup, startup gyro calibration, Z-axis angle integration for pivot turns, and tilt cutoff protection.
- `gps_nav.ino` — NMEA parsing with `TinyGPSPlus`, GPS + MPU6050 heading fusion, target bearing/distance math, and stuck detection.
- `web_control.ino` — Hosts the ESP32 Access Point (`192.168.4.1`) and browser UI for live telemetry, speed presets, and GPS waypoint commands.
- `ai_brain.ino` — Embedded neural network inference exported from the PPO training pipeline for autonomous steering.

### Simulation (`Spectre-32-Simulation/`)
Before deploying to the physical rover, the navigation policy was trained and tested in Webots R2025a:

- `AI_Training/train.py` & `webots_bridge.py` — PPO training script and Python bridge interfacing with the Webots environment.
- `controllers/spectre32_ai_controller/spectre32_ai_controller.py` — Controller used to run and evaluate the trained AI model inside Webots.
- `controllers/spectre32_controller/spectre32_controller.py` — Base Webots robot controller for movement and sensor testing.
- `worlds/spectre32_training with obstacale change.wbt` — Custom Webots world with obstacles used during training.

## Running the Firmware

1. Open `spectre32-firmware/Spectre-32/Spectre-32.ino` in the Arduino IDE (all 5 `.ino` tabs will load together).
2. Install the `TinyGPSPlus` library and select your ESP32 board and COM port.
3. Upload the code, connect to the ESP32 Wi-Fi network, and open `http://192.168.4.1` in any browser to access the control dashboard.

   
## What I Learned & Next Steps

- **Sim-to-Real Integration:** Deploying a Webots-trained RL policy onto a real ESP32 showed me how physical motor friction, battery voltage drops, and sensor noise differ from simulation—which pushed me to build deterministic safety layers (18 cm emergency braking and MPU6050 tilt cutoffs).
- **Sensor Fusion & Hardware Debugging:** Combining GPS Course-Over-Ground with MPU6050 Z-axis gyro integration gave me hands-on experience in handling UART/I2C timing, startup calibration, and real-world drift.
- **Next Upgrade:** Migrating this modular Arduino codebase to **ESP-IDF with FreeRTOS** tasks for tighter real-time scheduling across sensors and motor control.

**About Me:** Supratim Naskar — 3rd-year B.Tech ECE student (MAKAUT) passionate about Embedded Systems, Firmware Development, IoT, and Autonomous Robotics.


## License

This project is licensed under the MIT License. 



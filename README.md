# CBR RoboCup WORK 2024 — Autonomous Robot "Jabu" (3rd Place National)

Embedded control and computer vision codebase for **Jabu**, an autonomous mobile robot developed by **Droid (University of Brasília Robotics Team)** for the **Brazilian Robotics Competition (CBR 2024 – Petrobras)**, achieving **3rd Place nationally in the WORK category**.

[CBR RoboCup WORK 2024 Rulebook (PDF)](https://github.com/user-attachments/files/16773932/CBR_RoboCup_Work_Rulebook_2024.1.pdf)

---

## Overview

The WORK category challenges autonomous robots to navigate, perceive markers, and execute industrial-inspired logistics tasks without human intervention. Jabu uses a two-layer hardware/software architecture:

- **High-Level Perception (Raspberry Pi — Python & OpenCV):** Real-time camera capture (`cv2.VideoCapture`) and **AprilTag** fiducial marker detection (`apriltag`) for landmark and object identification, prepared to stream tag IDs over UART serial to the low-level controller.
- **Low-Level Motion & Sensor Control (Arduino Mega 2560 — C++ / PlatformIO):** Modular embedded firmware handling differential/omnidirectional kinematics, DC motor drivers (**BTS7960** & **L298N**), line-following control, gyroscope orientation, ultrasonic distance sensing, and color sensors.

---

## Tech Stack

- **Embedded Firmware:** C / C++, PlatformIO (`atmelavr` / Arduino framework)
- **Computer Vision:** Python 3, OpenCV, `apriltag`
- **Hardware:** Arduino Mega 2560, Raspberry Pi, BTS7960 / L298N motor drivers, IR, Ultrasonic, Color, and Gyroscope sensors

---

## Repository Structure

```text
.
├── Movement/                      # PlatformIO C++ firmware (Arduino Mega 2560)
│   ├── platformio.ini             # Board config & libraries (Servo, RunningAverage, BTS7960)
│   ├── include/                   # Hardware driver headers (DC_Motor, L298N, Gyroscope, IRSensor, Ultrassonic_Sensor)
│   └── src/
│       ├── main.cpp               # Main embedded control loop
│       └── controleGeral/         # Robot kinematics, line follower, and color sensor modules
└── vision/
    └── main.py                    # OpenCV + AprilTag real-time vision pipeline (Raspberry Pi)
```

---

## Setup & Running

### 1. Clone the Repository

```bash
git clone https://github.com/mariosantos-05/CBR-Work-2024.git
cd CBR-Work-2024
```

### 2. Build & Flash Embedded Firmware (PlatformIO)

```bash
cd Movement
pio run                  # Compile firmware for Arduino Mega 2560
pio run --target upload  # Flash to connected board
```

### 3. Run Vision Pipeline (Raspberry Pi / Linux)

```bash
cd vision
pip install opencv-python apriltag pyserial
python3 main.py
```

---

## Maintainers

- [Mario Augusto Vieira dos Santos](https://github.com/mariosantos-05)
- [Guilherme Andrade](https://github.com/Quilherpreto)

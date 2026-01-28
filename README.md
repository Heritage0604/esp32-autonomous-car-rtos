# ESP32 Autonomous Rover (RTOS-Based Navigation Platform)

> “One small step for autonomous systems, one big step for me.”

An RTOS-based autonomous robotic platform built on the ESP32, integrating GPS waypoint navigation, IMU sensor fusion using a complementary filter for stable roll, pitch, and yaw estimation, and real-time telemetry transmission via ESP-NOW. The system is designed to be scalable, with planned migration to Raspberry Pi and future SLAM capabilities.

---

## 🚗 Project Overview

This project implements autonomous navigation on a resource-constrained embedded system using **FreeRTOS on ESP32**. The robot computes its position and heading in real time, navigates toward a GPS target using closed-loop control, and transmits telemetry to a wireless ground station.

Key focus areas:
- Real-time task scheduling
- Sensor fusion
- Embedded control systems
- Wireless telemetry
- Scalable autonomy architecture

---

## 🔧 Hardware Components

- ESP32 (main controller)
- NEO-6M GPS module
- GY-87 IMU module  
  - MPU6050 (accelerometer + gyroscope)  
  - Magnetometer (heading)
- Ultrasonic distance sensor
- DC motors + motor driver (e.g., L298N / TB6612FNG)
- Power system (battery + regulation)
- Ground station ESP32 (telemetry receiver)

---

## 🧠 System Architecture

### FreeRTOS Tasks

Typical task separation:

- **GPS Task** — Reads and parses GPS data  
- **IMU Task** — Reads gyroscope, accelerometer, and magnetometer  
- **Sensor Fusion Task** — Complementary filter for roll, pitch, and yaw  
- **Navigation Task** — Bearing and distance computation  
- **Control Task** — Proportional (P) motor control  
- **Telemetry Task** — Sends data to ground station via ESP-NOW  

Tasks communicate using queues, semaphores, and shared data structures.

---

## 📐 State Estimation

- Gyroscope and accelerometer data are fused using a **complementary filter**
- Provides stable estimates of:
  - Roll
  - Pitch
  - Yaw
- Magnetometer is used to correct heading drift for navigation

This balances:
- Gyro short-term stability
- Accelerometer long-term reference

---

## 🧭 Navigation and Control

1. GPS provides current latitude and longitude  
2. Target coordinates are predefined  
3. Distance and bearing to target are computed using geodesic formulas  
4. Current heading is obtained from IMU + magnetometer  
5. Heading error = desired bearing − current heading  
6. A **P-controller** adjusts left and right motor speeds  

Ultrasonic sensor data can be used to modify or stop motion for obstacle avoidance.

---

## 📡 Telemetry System

- Protocol: **ESP-NOW**
- Low-latency peer-to-peer communication
- Transmitted data includes:
  - GPS position
  - Heading
  - Distance to target
  - IMU values
  - System status

The ground station ESP32 receives and displays or logs telemetry.

---

## 🛠 Software Stack

- ESP32 Arduino Core
- FreeRTOS
- I2C sensor drivers
- ESP-NOW communication stack

---

## ▶️ How to Build and Run

1. Install **Arduino IDE** or **PlatformIO**
2. Install **ESP32 board support package**
3. Connect hardware according to wiring diagram
4. Configure:
   - Target GPS coordinates
   - Ground station MAC address
5. Upload firmware to the ESP32
6. Power the rover and ground station

> Detailed wiring diagrams and setup guides will be added in future updates.

---

## 🚀 Future Work

- Migration of high-level navigation to **Raspberry Pi**
- Advanced sensor fusion (Kalman filtering)
- Wheel odometry integration
- Camera and LiDAR support
- Visual-inertial SLAM
- ROS2-based autonomy stack

---

## 🤝 Contributing

Contributions, bug reports, and feature suggestions are welcome.  
Please open an issue or submit a pull request.

---

## 📜 License

This project is licensed under the **MIT License**.  
See the `LICENSE` file for details.

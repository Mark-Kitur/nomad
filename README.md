![PIC](image.jpeg)

# Autonomous Waste Collection and Sorting AGV

An autonomous four-wheel mobile robot developed for the Robotics Dojo competition. The system was designed to detect waste, navigate through its environment, collect objects, and transport them to designated disposal locations for sorting.

## Project Overview

The robot integrates embedded motor control, real-time firmware, ROS 2-based autonomous navigation, LiDAR odometry, and a camera-based waste detection system to perform waste collection and sorting tasks.

The project combines low-level embedded control with high-level robotics software, coordinating motor controllers, sensors, perception, navigation, and a waste collection and offloading mechanism.

## Objectives

- Detect and identify waste objects.
- Navigate autonomously within the competition environment.
- Collect waste and transport it to designated locations.
- Sort waste according to its classification.
- Accurately position itself for waste offloading.

## Technology Stack

- **Robot middleware:** ROS 2
- **Main computer:** Raspberry Pi 5
- **Microcontrollers:** ESP32 / Arduino-based controllers
- **Motor control:** Encoder feedback, PID control, feedforward
- **Real-time firmware:** FreeRTOS
- **Navigation:** Nav2
- **Odometry:** RF2O LiDAR odometry
- **Perception:** Camera-based waste detection
- **Hardware integration:** ROS 2 Control

## Repository Structure

<details>
<summary><strong>View repository folder structure</strong></summary>

```text
.
├── README.md
├── LICENSE
├── src/
│   ├── four_wheel_hardware/
│   ├── four_wheels_arduino/
│   ├── four_wheels_robot/
│   ├── rf2o_laser_odometry/
│   ├── sllidar_ros2/
│   ├── send_msg.sh
│   └── offload_command.sh
│
├── docs/
│   ├── architecture/
│   ├── hardware/
│   ├── embedded/
│   ├── ros2/
│   ├── navigation/
│   ├── perception/
│   ├── collection-mechanism/
│   ├── testing/
│   └── troubleshooting/
│
├── media/
│   ├── images/
│   ├── videos/
│   └── diagrams/
│
└── resources/
    ├── datasheets/
    └── references/
```

</details>

## Documentation

Detailed documentation covering the robot architecture, embedded control, navigation, perception, hardware integration, engineering challenges, and lessons learned will be added progressively.

---

*Developed as a collaborative robotics project for Robotics Dojo.*

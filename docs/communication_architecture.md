# Communication Architecture

## 1. Overview

The robot uses a distributed communication architecture to connect its high-level computing platform with the embedded motor-control system.

The Raspberry Pi 5 runs ROS 2 Jazzy Jalisco and handles high-level robot operations, while an ESP32 manages low-level motor control and encoder feedback.

Communication between the Raspberry Pi 5 and ESP32 is established through a USB serial connection operating at 115200 baud. A custom ROS 2 Control hardware interface plugin, developed by a team member, provides the integration between the ROS 2 control framework and the physical robot hardware.

The communication is bidirectional. The Raspberry Pi 5 sends motor-control commands to the ESP32, while the ESP32 returns wheel joint position and velocity feedback.

A comma-separated values (CSV) format is used for serial data exchange.

## 2. Communication Architecture

The main drive-system communication path is organized as follows:

```text
             RASPBERRY PI 5
             Ubuntu + ROS 2 Jazzy
                     |
                     |
                ROS 2 Control
                     |
                     |
          Custom Hardware Interface
               (Team-developed)
                     |
                     |
              USB Serial
              115200 baud
              CSV protocol
                     |
                     |
                   ESP32
              Embedded Firmware
                     |
              +------+------+
              |             |
         Motor Driver 1  Motor Driver 2
              |             |
              +------+------+
                     |
                Four DC Motors
                     |
                Wheel Encoders
                     |
                   ESP32
                     |
                USB Serial
                     |
          Custom Hardware Interface
                     |
                ROS 2 Control
                     |
              Wheel Joint States
```

The Raspberry Pi 5 handles high-level control, while the ESP32 executes the embedded motor-control algorithms.

## 3. Raspberry Pi 5 to ESP32 Communication

The Raspberry Pi 5 communicates with the ESP32 through a USB serial connection configured at 115200 baud.

On the ROS 2 side, a custom hardware interface plugin integrates the physical drive system with ROS 2 Control. The plugin was developed by a team member and provides the interface between the ROS 2 control framework and the ESP32 firmware.

The communication protocol uses CSV-formatted messages, with values separated by commas.

The serial interface supports two directions of communication:

- **Command transmission:** Movement-related commands are sent from the Raspberry Pi 5 to the ESP32.
- **Feedback transmission:** Wheel joint position and velocity measurements are returned from the ESP32 to the Raspberry Pi 5.

The custom hardware interface handles the integration of these serial messages with the ROS 2 Control framework.

## 4. ESP32 to Motor Drivers

The ESP32 controls two motor drivers responsible for operating the robot's four DC geared motors.

The embedded firmware generates PWM signals to regulate motor operation. Motor direction and speed are controlled through the appropriate motor-driver input signals.

The motor drivers provide the power switching required to operate the motors, while the ESP32 executes the motor-control logic.

## 5. Encoder Feedback

Wheel encoders provide rotational feedback to the ESP32.

The firmware processes encoder measurements and calculates the corresponding wheel joint positions and velocities.

The feedback includes:

- **Joint position:** Wheel rotational position, expressed in radians.
- **Joint velocity:** Wheel rotational velocity, expressed in radians per second (rad/s).

These measurements are transmitted to the Raspberry Pi 5 through the USB serial connection.

The returned feedback allows ROS 2 Control to obtain the drive system's measured state.

At the embedded level, encoder measurements are also used by the PID controllers for closed-loop motor speed regulation.

## 6. Communication Flow

The main drive-control communication sequence is:

1. ROS 2 generates a movement command.
2. ROS 2 Control processes the command through its configured controller.
3. The custom hardware interface converts the required command into the serial communication format.
4. The command is transmitted to the ESP32 over USB serial.
5. The ESP32 processes the received command.
6. The embedded motor-control system calculates the required PWM outputs using the PID control logic.
7. The two motor drivers operate the four DC motors.
8. Wheel encoders provide rotational feedback to the ESP32.
9. The ESP32 calculates wheel joint positions and velocities.
10. The feedback is transmitted to the Raspberry Pi 5 through USB serial.
11. The custom hardware interface makes the returned state information available to ROS 2 Control.

This arrangement connects high-level movement commands with low-level motor actuation and feedback.

## 7. Communication Configuration

The main communication parameters are summarized below.

| Parameter | Configuration |
|---|---|
| Host platform | Raspberry Pi 5 |
| Embedded controller | ESP32 |
| Communication interface | USB Serial |
| Baud rate | 115200 |
| Data format | CSV |
| Data direction | Bidirectional |
| Command destination | ESP32 |
| Feedback source | ESP32 |
| Feedback measurements | Wheel joint positions and velocities |
| Position unit | Radians |
| Velocity unit | Rad/s |
| ROS 2 integration | Custom ROS 2 Control hardware interface |

## 8. Communication Challenges

The distributed architecture requires reliable communication between the Raspberry Pi 5 and ESP32.

The embedded firmware also performs multiple concurrent operations, including motor control and waste-handling operations. These activities must be coordinated to avoid interfering with serial communication and motor-control execution.

The implementation and resolution of specific communication issues will be documented alongside the FreeRTOS and motor-control documentation.

---

*This document describes the communication architecture connecting ROS 2 Jazzy on the Raspberry Pi 5 with the ESP32-based embedded motor-control system.*

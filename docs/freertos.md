# FreeRTOS Task Management

## 1. Overview

The Robotics Dojo AGV uses FreeRTOS on the ESP32 to manage concurrent embedded operations.

The ESP32 is responsible for low-level motor control, encoder feedback, communication with the Raspberry Pi 5, and operation of the waste-offloading mechanism.

These operations have different execution requirements. Motor control and communication need to remain responsive while the offloading mechanism performs its own operations.

FreeRTOS provides a multitasking environment that allows these activities to execute as separate tasks rather than relying on one sequential execution flow.

## 2. Why FreeRTOS Was Used

Initially, operations associated with the waste-offloading mechanism could introduce delays that affected communication between the Raspberry Pi 5 and ESP32.

Since the ESP32 also handles motor control and serial communication, blocking execution during offloading could interfere with other operations.

FreeRTOS was used to separate these responsibilities into concurrent tasks.

This allows the ESP32 to manage multiple operations while reducing the impact of time-consuming activities on communication and motor-control responsiveness.

## 3. Task-Based Architecture

The ESP32 firmware uses separate tasks to manage different responsibilities.

The main operations include:

### 3.1 Motor Control Task

Responsible for low-level drive-system operations, including:

- Processing motor-control commands.
- Updating motor-control outputs.
- Managing PWM signals.
- Applying PID-based speed regulation.

### 3.2 Encoder Feedback and Speed Regulation

The motor-control system uses encoder feedback to monitor the rotational speed of each motor.

The feedback is used by the PID control implementation to calculate individual motor-control outputs.

### 3.3 Serial Communication Task

Handles communication between the Raspberry Pi 5 and ESP32 through USB serial.

The communication operates at 115200 baud and uses a comma-separated text-based protocol.

The ESP32 receives movement commands and transmits wheel feedback to the Raspberry Pi 5.

### 3.4 Waste-Offloading Task

A dedicated FreeRTOS task manages the waste-offloading mechanism.

Separating offloading operations from the other firmware responsibilities prevents delays associated with the mechanism from unnecessarily interrupting communication and motor-control operations.

This was particularly important because offloading operations could otherwise affect the responsiveness of the Raspberry Pi 5–ESP32 communication link.

## 4. Concurrent Execution

FreeRTOS allows the ESP32 to schedule multiple tasks independently.

Instead of executing every operation sequentially, the firmware separates responsibilities so that one operation does not unnecessarily block another.

For example, the waste-offloading task can manage the offloading mechanism while the communication and motor-control tasks continue executing.

This improves the organisation of the firmware and helps maintain responsiveness during robot operation.

## 5. Engineering Challenge and Solution

### 5.1 The Challenge

During development, delays associated with the waste-offloading mechanism affected communication between the Raspberry Pi 5 and ESP32.

The issue arose because offloading operations could interfere with other activities handled by the microcontroller.

This was problematic because the Raspberry Pi 5 relies on the serial connection to send movement commands and receive wheel feedback.

### 5.2 The Solution

A dedicated FreeRTOS task was introduced for the waste-offloading mechanism.

By separating offloading operations from the other firmware responsibilities, the ESP32 could manage the mechanism without allowing its execution to unnecessarily interrupt serial communication.

This task-based approach improved the responsiveness of the firmware and addressed the communication delays encountered during offloading.

## 6. Benefits of Using FreeRTOS

Using FreeRTOS provided several advantages:

- **Task separation:** Different hardware responsibilities are organised into independent tasks.
- **Improved responsiveness:** Time-consuming offloading operations are separated from communication and motor-control activities.
- **Concurrent execution:** Multiple embedded operations can be scheduled by the RTOS.
- **Maintainability:** Separating firmware responsibilities makes the system easier to understand and extend.
- **System integration:** Supports the coordination of motor control, serial communication, and waste handling on a single ESP32.

## 7. Summary

FreeRTOS provided the multitasking foundation for the ESP32 firmware.

By separating motor control, communication, encoder feedback, and waste-offloading responsibilities, the firmware could manage concurrent operations more effectively.

The introduction of a dedicated waste-offloading task addressed delays that had affected communication between the Raspberry Pi 5 and ESP32.

This was an important firmware improvement because it allowed the robot's drive system, communication link, and waste-handling mechanism to operate more effectively within the same embedded system.

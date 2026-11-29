# Motor Control

## 1. Overview

The Robotics Dojo AGV uses a four-wheel differential-drive system controlled by an ESP32 microcontroller. The ESP32 manages motor actuation and speed regulation, while the Raspberry Pi 5 handles high-level movement commands through ROS 2 Jazzy.

The motor-control system uses PWM signals to drive the DC motors and encoder feedback to monitor their rotational speeds. A shared PID control implementation regulates all four motors, with each motor receiving independent feedback and producing its own control output.

This arrangement separates high-level robot motion control from low-level motor regulation.

## 2. Motor Control Hardware

The drive system consists of:

- One ESP32 microcontroller responsible for low-level motor control.
- Two L298N motor drivers.
- Four DC geared motors.
- Wheel encoders providing rotational feedback.

The ESP32 generates the control signals required by the motor drivers. The motor drivers provide the power interface between the control electronics and the four DC motors.

Each motor has its own encoder feedback source, allowing its rotational speed to be monitored independently.

## 3. Control Architecture

Motor control is distributed between the Raspberry Pi 5 and the ESP32.

The Raspberry Pi 5 runs Ubuntu and ROS 2 Jazzy. It handles high-level robotics operations and sends movement commands to the ESP32 through a USB serial connection.

The ESP32 receives these commands and performs the low-level motor-control operations. It generates PWM signals for the motor drivers and uses encoder feedback to regulate the speed of each motor.

The control responsibilities are divided as follows:

**Raspberry Pi 5**
- Runs ROS 2 Jazzy.
- Handles high-level robot movement commands.
- Communicates with the ESP32 through USB serial.
- Receives wheel position and velocity feedback.

**ESP32**
- Receives movement commands from the Raspberry Pi 5.
- Controls the four DC motors through the two L298N drivers.
- Reads encoder feedback from each motor.
- Applies PID-based speed regulation.
- Generates individual PWM control outputs.

## 4. PWM Motor Control

The ESP32 uses Pulse Width Modulation (PWM) to control the motors through the L298N motor drivers.

PWM regulates the average voltage applied to a motor by switching the driver output on and off at a controlled duty cycle. Changing the duty cycle changes the effective power delivered to the motor and therefore influences its rotational speed.

The ESP32 calculates the required control output and converts it into a PWM duty cycle for the corresponding motor.

The motor drivers then apply the resulting signals to the four DC motors.

## 5. Encoder Feedback

Each of the four motors has an encoder that provides feedback about its rotational movement.

The ESP32 uses the encoder signals to obtain the measured rotational speed of each motor. These measurements are used by the PID control implementation to determine how closely each motor is following its target speed.

Keeping the feedback independent allows the controller to account for differences in motor loading, friction, and mechanical characteristics.

## 6. Closed-Loop Motor Control

The drive system uses a shared PID control implementation to regulate the speed of all four DC motors.

Although the same PID control logic is used, each motor has an independent encoder feedback source. The controller evaluates the speed error for each motor separately and calculates an individual control output.

Consequently, the four motors can receive different control outputs even when they use the same PID control implementation.

The control process follows these steps:

1. A movement command is received from the Raspberry Pi 5.
2. The ESP32 determines the target speed for each motor.
3. Each motor's encoder provides its measured rotational speed.
4. The PID algorithm calculates the speed error for each motor independently.
5. An individual control output is calculated for each motor.
6. The ESP32 converts the control outputs into PWM duty cycles.
7. The two motor drivers apply the corresponding outputs to the four motors.
8. The process repeats as new encoder measurements become available.

This arrangement allows each motor to respond independently to differences in load, friction, and mechanical characteristics while sharing the same PID control implementation.

## 7. Differential-Drive Operation

The robot uses a four-wheel differential-drive arrangement.

Movement is achieved by controlling the rotational speeds of the left and right sides of the robot. Differences between the speeds of the two sides allow the robot to move forward, reverse, and turn.

The ESP32 handles the individual motor-speed regulation, while the high-level movement commands originate from the Raspberry Pi 5 through the ROS 2 control architecture.

## 8. Relationship with ROS 2 Control

ROS 2 Control provides the interface between the robot's high-level movement control and its motor hardware.

The Raspberry Pi 5 runs ROS 2 Jazzy and communicates with the ESP32 through a custom ROS 2 Control hardware interface using USB serial communication.

The hardware interface was developed by another team member. It handles communication between ROS 2 Control and the ESP32.

The ESP32 remains responsible for low-level motor actuation and PID-based speed regulation.

The ESP32 also sends wheel feedback to the Raspberry Pi 5, including wheel joint positions in radians and velocities in radians per second.

This integration allows ROS 2 to interact with the physical drive system while keeping the low-level motor-control operations on the microcontroller.

## 9. Summary

The motor-control system combines ESP32-based embedded control, PWM motor actuation, encoder feedback, and PID-based speed regulation.

A shared PID control implementation is used across the four motors, with independent feedback and individual control outputs for each motor. This enables the drive system to regulate each motor's speed separately while supporting the robot's four-wheel differential-drive operation.

The Raspberry Pi 5 and ROS 2 Jazzy handle high-level movement control, while the ESP32 performs the real-time motor-control operations.

# Power System

## 1. Overview

The robot uses a 20 V LiPo battery pack sourced from a cordless hand drill as its primary power source.

The electrical power system distributes energy to the computing platform, four-wheel drive system, embedded controller, and waste-offloading mechanism.

DC-DC step-down converters are used to obtain the required voltage levels for the different subsystems. This separates the power requirements of the computing and actuation components and provides the appropriate supply voltages for their operation.

## 2. Main Power Source

The primary power source is a 20 V LiPo battery pack originally designed for a cordless hand drill.

The battery supplies the main electrical power for the robot. Its output is distributed to different power conversion stages to supply the individual subsystems.

## 3. Power Distribution

The robot uses different voltage levels to supply its major electrical components.

| Voltage | Application | Component |
|---|---|---|
| 20 V | Main power source | LiPo battery |
| 12 V | Drive motor supply | Two L298N motor drivers |
| 6 V | Waste offloading | Offloading motor |
| 5 V | Computing power | Raspberry Pi 5 |

### 3.1 Power Distribution Diagram

```text
             20 V LiPo Battery
              (Hand Drill Pack)
                     |
          +----------+----------+
          |          |          |
          |          |          |
      12 V DC-DC  6 V DC-DC   5 V DC-DC
      Converter   Converter   Converter
          |          |          |
          |          |          |
      +---+---+      |       Raspberry Pi 5
      |       |      |
   L298N   L298N   Offloading
   Driver  Driver    Motor
      |       |
      +---+---+
          |
     Four DC Motors
```

## 4. Drive System Power

The four-wheel drive system is powered through two L298N motor drivers.

A DC-DC step-down converter reduces the battery voltage from 20 V to 12 V for the motor-driver supply.

The ESP32 generates PWM and direction control signals for the motor drivers. The drivers handle the electrical switching required to operate the four DC geared motors.

## 5. Raspberry Pi 5 Power Supply

The Raspberry Pi 5 receives its power through a DC-DC step-down converter that provides a nominal 5 V output.

During system integration, the Raspberry Pi experienced undervoltage conditions caused by inadequate power wiring.

The original wiring was approximately 30 AWG. This was replaced with thicker 18 AWG wiring, with direct soldered connections to the USB-C power terminals.

The modification improved power delivery and resolved the observed undervoltage problem.

## 6. Waste-Offloading Motor Power

The waste-offloading mechanism uses a separate 6 V supply obtained through a DC-DC step-down converter.

This provides the required supply voltage for the motor responsible for the waste-offloading operation.

Separating this supply from the drive motor voltage allows the offloading mechanism to operate at its required voltage level.

## 7. Power System Challenges

### 7.1 Raspberry Pi Undervoltage

During integration, the Raspberry Pi 5 experienced undervoltage conditions.

The original power wiring was approximately 30 AWG. The wiring was replaced with 18 AWG conductors, and the connections were soldered directly to the USB-C power terminals.

This reduced the voltage drop associated with the power wiring and resolved the observed undervoltage problem.

## 8. Summary

The robot's electrical power architecture is built around a 20 V LiPo battery pack, with DC-DC converters providing different voltage levels for the computing, locomotion, and waste-offloading subsystems.

The system uses:

- 20 V for the main battery supply.
- 12 V for the two drive motor drivers.
- 6 V for the waste-offloading motor.
- 5 V for the Raspberry Pi 5.

Appropriate power distribution and wiring are essential to maintaining stable operation, particularly when the computing platform and motor-driven subsystems operate simultaneously.

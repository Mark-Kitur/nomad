# PID Control

## 1. Overview

The Robotics Dojo AGV uses Proportional-Integral-Derivative (PID) control to regulate the rotational speed of its four DC geared motors.

The PID controller runs on the ESP32 and uses encoder feedback to compare the actual motor speed against the target speed. Based on the resulting error, it calculates a control output that is converted into a PWM duty cycle for the corresponding motor.

The system uses the same PID control implementation and gain values across all four motors. However, each motor has an independent encoder feedback source and its own control output.

## 2. PID Control Architecture

The PID control process operates independently for each motor.

For every motor, the ESP32:

1. Receives or determines the target rotational speed.
2. Reads the corresponding encoder feedback.
3. Calculates the difference between the target and measured speeds.
4. Processes the error using the PID algorithm.
5. Generates an individual control output.
6. Converts the output into a PWM duty cycle.
7. Updates the motor driver accordingly.

Although the same PID control logic and gain values are shared, each motor can produce a different output because its measured speed and resulting error may differ.

## 3. PID Control Components

The PID controller combines three control terms.

### 3.1 Proportional Term (P)

The proportional term responds to the current speed error.

A larger error produces a stronger proportional response, helping the motor approach its target speed.

### 3.2 Integral Term (I)

The integral term accumulates speed error over time.

It helps compensate for persistent errors, such as those caused by motor loading or mechanical differences, and improves steady-state speed regulation.

### 3.3 Derivative Term (D)

The derivative term responds to changes in the speed error.

It helps influence the controller's response as the error changes, contributing to improved stability and reduced overshoot.

## 4. PID Output

For each motor, the controller calculates its output using the proportional, integral, and derivative terms.

The general continuous-time PID expression is:

\[
u(t)=K_p e(t)+K_i\int_0^t e(\tau)d\tau+K_d\frac{de(t)}{dt}
\]

Where:

- \(u(t)\) is the controller output.
- \(e(t)\) is the speed error.
- \(K_p\) is the proportional gain.
- \(K_i\) is the integral gain.
- \(K_d\) is the derivative gain.

The resulting output is used to determine the PWM command applied to the corresponding motor.

## 5. Independent Motor Feedback

Each of the four motors has its own encoder feedback source.

The ESP32 evaluates the speed error independently for each motor and calculates a separate control output.

This is important because the motors may experience different loads, friction, and operating conditions.

The controller can therefore adjust each motor independently while maintaining a shared PID control implementation and common gain values.

## 6. PID Tuning Using Ziegler–Nichols

The PID gains were tuned using the Ziegler–Nichols method, a structured approach for obtaining initial controller parameters.

### 6.1 Determining the Ultimate Gain and Period

The tuning procedure begins by disabling the integral and derivative terms:

\[
K_i=0,\qquad K_d=0
\]

The proportional gain \(K_p\) is gradually increased until the motor-speed response exhibits sustained oscillations with a steady, constant amplitude.

At this point:

- **Ultimate gain (\(K_u\)):** The proportional gain at which sustained oscillations occur.
- **Ultimate period (\(T_u\)):** The time taken to complete one oscillation cycle.

These values are then used to calculate the initial PID gains.

### 6.2 Ziegler–Nichols Gain Calculations

The classic Ziegler–Nichols closed-loop tuning rules provide the following gain settings:

| Controller | \(K_p\) | \(K_i\) | \(K_d\) |
| :--------- | :------ | :--------- | :---------- |
| P | \(0.50K_u\) | — | — |
| PI | \(0.45K_u\) | \(0.54K_u/T_u\) | — |
| PID | \(0.60K_u\) | \(1.2K_u/T_u\) | \(0.075K_uT_u\) |

For the AGV's PID speed controller, the initial gain settings are calculated using:

\[
K_p=0.60K_u
\]

\[
K_i=\frac{1.2K_u}{T_u}
\]

\[
K_d=0.075K_uT_u
\]

### 6.3 Practical Considerations

The Ziegler–Nichols method provides a starting point rather than necessarily producing the optimal controller settings.

Its calculated gains can result in an aggressive response, including overshoot and oscillations. Therefore, the resulting parameters should be refined through practical testing to achieve the desired motor-speed response and stability.

The same final PID gain values are used across all four motors:

- Proportional gain (\(K_p\)): To be added
- Integral gain (\(K_i\)): To be added
- Derivative gain (\(K_d\)): To be added

Although the gains are shared, each motor maintains independent encoder feedback and produces its own PID control output.

## 7. Summary

PID control provides closed-loop speed regulation for the AGV's four DC geared motors.

The ESP32 uses independent encoder feedback for each motor and calculates four individual control outputs using the same PID implementation and gain values.

The Ziegler–Nichols method was used to tune the controller gains. The resulting parameters provide an initial basis for motor-speed regulation and can be refined through practical testing.

This allows the motors to respond independently to variations in their operating conditions while supporting coordinated four-wheel differential-drive movement.

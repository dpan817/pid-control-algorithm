# PID Controller Documentation

## Table of Contents
1. [Introduction](#introduction)
2. [Theory](#theory)
3. [Implementation Details](#implementation-details)
4. [API Reference](#api-reference)
5. [Usage Examples](#usage-examples)

## Introduction

A Proportional-Integral-Derivative (PID) controller is a control loop mechanism employing feedback that is widely used in industrial control systems and other applications requiring continuously modulated control. This implementation provides a flexible and robust PID controller suitable for various control applications.

## Theory

The PID controller calculates an error value as the difference between a desired setpoint (SP) and a measured process variable (PV). The controller attempts to minimize the error by adjusting the process control inputs using three corrective terms:

- **Proportional (P)**: Based on the present error
- **Integral (I)**: Based on the accumulation of past errors  
- **Derivative (D)**: Based on the prediction of future errors

The control output is calculated as:

```
output = Kp * error + Ki * integral + Kd * derivative
```

Where:
- `error = setpoint - measurement`
- `integral = ∫ error dt`
- `derivative = d(error)/dt`

## Implementation Details

### Class: PIDController

The PIDController class implements the classic PID algorithm with the following features:

- Configurable Kp, Ki, and Kd gains
- Dynamic setpoint adjustment
- Automatic time difference calculation
- Proper handling of first update edge cases
- Reset functionality

### Key Methods

#### `__init__(kp, ki, kd, setpoint)`
Initializes the PID controller with specified parameters.

#### `update(measurement, dt=None)`
Updates the controller with a new measurement and returns the control output.

#### `set_setpoint(setpoint)`
Changes the target setpoint dynamically.

#### `set_tunings(kp, ki, kd)`
Adjusts the PID tuning parameters during operation.

#### `reset()`
Resets the internal state of the controller.

## API Reference

### PIDController(kp=1.0, ki=0.0, kd=0.0, setpoint=0.0)

Initializes a new PID controller.

**Parameters:**
- `kp` (float): Proportional gain
- `ki` (float): Integral gain
- `kd` (float): Derivative gain
- `setpoint` (float): Target value to achieve

### update(measurement, dt=None)

Calculates the control output based on the current measurement.

**Parameters:**
- `measurement` (float): Current measured value from the process
- `dt` (float, optional): Time difference since last update; if None, calculated automatically

**Returns:**
- `float`: Control output value

### set_setpoint(setpoint)

Changes the target setpoint.

**Parameters:**
- `setpoint` (float): New target value

### set_tunings(kp, ki, kd)

Adjusts the PID parameters.

**Parameters:**
- `kp` (float): New proportional gain
- `ki` (float): New integral gain
- `kd` (float): New derivative gain

### reset()

Resets the internal state of the controller, clearing accumulated integral and stored error values.

## Usage Examples

### Basic Usage

```python
from src.pid_controller import PIDController

# Create a PID controller
pid = PIDController(kp=1.0, ki=0.1, kd=0.05, setpoint=10.0)

# In your control loop
while True:
    measurement = get_sensor_reading()
    output = pid.update(measurement, dt=0.01)  # 10ms time step
    apply_control_action(output)
```

### Tuning Parameters Dynamically

```python
# Adjust parameters based on operating conditions
pid.set_tunings(kp=2.0, ki=0.2, kd=0.1)

# Change setpoint mid-operation
pid.set_setpoint(15.0)
```

### Complete Control System Example

```python
import time
from src.pid_controller import PIDController

# Initialize controller
pid = PIDController(kp=0.5, ki=0.1, kd=0.02, setpoint=50.0)

# Control loop
last_time = time.time()
while True:
    current_time = time.time()
    dt = current_time - last_time
    
    # Get measurement from sensor
    measurement = read_temperature_sensor()
    
    # Calculate control output
    output = pid.update(measurement, dt)
    
    # Apply control (e.g., adjust heater power)
    set_heater_power(output)
    
    last_time = current_time
    
    # Wait for next iteration
    time.sleep(0.01)  # 10ms delay
```
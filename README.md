# PID Controller Implementation

This repository contains a classic Proportional-Integral-Derivative (PID) controller implementation with comprehensive test coverage.

## Overview

A PID controller is a control loop mechanism employing feedback that is widely used in industrial control systems and other applications requiring continuously modulated control. It calculates an error value as the difference between a desired setpoint and a measured process variable and applies a correction based on proportional, integral, and derivative terms.

## Features

- Classic PID controller implementation
- Configurable P, I, D gains
- Support for dynamic setpoint changes
- Comprehensive test suite covering all major functionality
- Auto-tuning capability (placeholder implementation)

## Installation

No special installation required. Simply clone the repository and use the module directly.

```bash
git clone https://github.com/dpan817/pid-control-algorithm.git
cd pid-control-algorithm
```

## Usage

```python
from src.pid_controller import PIDController

# Create a PID controller with specified gains
pid = PIDController(kp=1.0, ki=0.1, kd=0.05, setpoint=10.0)

# In your control loop:
while True:
    # Get current measurement from your system
    measurement = get_measurement_from_system()
    
    # Update the PID controller with the measurement
    output = pid.update(measurement, dt=time_since_last_update)
    
    # Apply the output to your system
    apply_control_output(output)
```

## Testing

Run the comprehensive test suite to verify the implementation:

```bash
python -m pytest tests/
```

Or run the tests directly:

```bash
python tests/test_pid_controller.py
```

## Project Structure

```
pid-control-algorithm/
├── src/
│   └── pid_controller.py     # Main PID controller implementation
├── tests/
│   └── test_pid_controller.py # Comprehensive test suite
├── docs/                     # Documentation
└── README.md                 # This file
```

## License

[Specify your preferred license here]
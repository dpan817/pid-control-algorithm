"""
Test suite for PID Controller Convergence Visualization
This file creates plots showing how the PID controller converges to the setpoint
"""

import sys
import os
import numpy as np
import matplotlib.pyplot as plt
from datetime import datetime

# Add the src directory to the path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from pid_controller import PIDController


def test_pid_convergence_curve():
    """
    Test and visualize PID controller convergence to setpoint
    Shows how the PID controller output and system response converge over time
    """
    print("Generating PID convergence visualization...")
    
    # Create a PID controller with example parameters
    pid = PIDController(kp=1.5, ki=0.2, kd=0.05, setpoint=10.0)
    
    # Reduced simulation parameters for faster execution
    dt = 0.02  # Larger time step
    total_time = 6.0  # Reduced total time
    num_steps = int(total_time / dt)
    
    # Arrays to store the data for plotting
    time_points = []
    setpoints = []
    measurements = []
    outputs = []
    errors = []
    
    # Initial conditions
    measurement = 0.0  # Start at 0
    
    print(f"Running simulation for {num_steps} steps...")
    
    for i in range(num_steps):
        current_time = i * dt
        
        # Update the PID controller with the current measurement
        output = pid.update(measurement, dt)
        
        # Simulate a simple first-order system response
        # The measurement changes based on the control output with some system dynamics
        # This simulates a physical system responding to the control input
        measurement += (output * 0.05 - 0.1 * measurement) * dt  # System dynamics
        
        # Store the values for plotting
        time_points.append(current_time)
        setpoints.append(pid.setpoint)
        measurements.append(measurement)
        outputs.append(output)
        errors.append(pid.setpoint - measurement)
        
        # Print progress every 200 steps instead of 1000 (since we have fewer total steps)
        if i % 200 == 0:
            print(f"Progress: {current_time:.2f}s / {total_time:.2f}s")
    
    print("Simulation completed. Generating plots...")
    
    # Create the plot with subplots
    fig, axes = plt.subplots(3, 1, figsize=(12, 10))
    fig.suptitle('PID Controller Convergence Analysis', fontsize=16)
    
    # Plot 1: Setpoint vs Measurement over time
    axes[0].plot(time_points, setpoints, '--', label='Setpoint', color='red', linewidth=2)
    axes[0].plot(time_points, measurements, label='Measurement', color='blue', linewidth=1.5)
    axes[0].set_ylabel('Value')
    axes[0].set_title('System Response vs Setpoint')
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)
    
    # Plot 2: Control Output over time
    axes[1].plot(time_points, outputs, label='Control Output', color='green', linewidth=1.5)
    axes[1].set_ylabel('Output')
    axes[1].set_title('PID Controller Output')
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)
    
    # Plot 3: Error over time
    axes[2].plot(time_points, errors, label='Error (Setpoint - Measurement)', color='orange', linewidth=1.5)
    axes[2].axhline(y=0, color='black', linestyle='-', alpha=0.3)
    axes[2].set_xlabel('Time (seconds)')
    axes[2].set_ylabel('Error')
    axes[2].set_title('Error Over Time (Convergence)')
    axes[2].legend()
    axes[2].grid(True, alpha=0.3)
    
    plt.tight_layout()
    
    # Save the plot
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    plot_filename = f"pid_convergence_plot_{timestamp}.png"
    plt.savefig(plot_filename, dpi=150, bbox_inches='tight')
    print(f"Plot saved as {plot_filename}")
    
    # Show the plot
    plt.show()
    
    # Calculate and print performance metrics
    final_error = abs(errors[-1])
    settling_time_idx = next((i for i, err in enumerate(errors) if abs(err) <= 0.02 * abs(pid.setpoint)), len(errors)-1)
    settling_time = time_points[settling_time_idx]
    
    overshoot = 0.0
    if max(measurements) > pid.setpoint:
        overshoot = ((max(measurements) - pid.setpoint) / pid.setpoint) * 100
    elif min(measurements) < pid.setpoint:
        overshoot = ((pid.setpoint - min(measurements)) / pid.setpoint) * 100
    
    print("\nPerformance Metrics:")
    print(f"Final Error: {final_error:.4f}")
    print(f"Settling Time (to 2% of setpoint): {settling_time:.2f} seconds")
    print(f"Overshoot: {max(overshoot, 0):.2f}%")
    print(f"Steady-state error: {abs(errors[-1]):.4f}")
    
    return {
        'time': time_points,
        'setpoint': setpoints,
        'measurement': measurements,
        'output': outputs,
        'error': errors,
        'final_error': final_error,
        'settling_time': settling_time,
        'overshoot': max(overshoot, 0)
    }


def test_different_pid_gains():
    """
    Test and compare convergence with different PID gain sets
    """
    print("\nTesting different PID gain combinations...")
    
    # Different sets of PID parameters to compare
    gain_sets = [
        {'kp': 0.5, 'ki': 0.1, 'kd': 0.02, 'label': 'Conservative'},
        {'kp': 1.5, 'ki': 0.2, 'kd': 0.05, 'label': 'Balanced'},
        {'kp': 3.0, 'ki': 0.4, 'kd': 0.1, 'label': 'Aggressive'}
    ]
    
    dt = 0.02  # Increased time step for faster execution
    total_time = 5.0  # Reduced time
    num_steps = int(total_time / dt)
    
    fig, axes = plt.subplots(2, 2, figsize=(15, 10))
    fig.suptitle('Comparison of Different PID Gain Settings', fontsize=16)
    
    all_data = {}
    
    for i, gains in enumerate(gain_sets):
        # Create PID controller with current gains
        pid = PIDController(
            kp=gains['kp'], 
            ki=gains['ki'], 
            kd=gains['kd'], 
            setpoint=10.0
        )
        
        # Simulation arrays
        time_points = []
        measurements = []
        errors = []
        
        measurement = 0.0  # Start at 0
        
        for step in range(num_steps):
            current_time = step * dt
            
            output = pid.update(measurement, dt)
            # Simulate system response
            measurement += (output * 0.05 - 0.1 * measurement) * dt
            
            time_points.append(current_time)
            measurements.append(measurement)
            errors.append(pid.setpoint - measurement)
        
        all_data[gains['label']] = {
            'time': time_points,
            'measurements': measurements,
            'errors': errors
        }
        
        # Plot response on subplot
        row = i // 2
        col = i % 2
        axes[row, col].plot(time_points, measurements, label=f"{gains['label']} Response", linewidth=1.5)
        axes[row, col].plot([0, total_time], [10, 10], '--', label='Setpoint', color='red', alpha=0.7)
        axes[row, col].set_title(f'{gains["label"]} Gains (Kp={gains["kp"]}, Ki={gains["ki"]}, Kd={gains["kd"]})')
        axes[row, col].set_ylabel('Response')
        axes[row, col].legend()
        axes[row, col].grid(True, alpha=0.3)
        
        # Plot error for each set in the bottom right subplot
        axes[1, 1].plot(time_points, [abs(e) for e in errors], label=f"{gains['label']} |Error|", linewidth=1.5)
    
    axes[1, 1].set_title('Absolute Error Comparison')
    axes[1, 1].set_xlabel('Time (seconds)')
    axes[1, 1].set_ylabel('|Error|')
    axes[1, 1].legend()
    axes[1, 1].grid(True, alpha=0.3)
    
    plt.tight_layout()
    
    # Save comparison plot
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    comparison_plot_filename = f"pid_gain_comparison_{timestamp}.png"
    plt.savefig(comparison_plot_filename, dpi=150, bbox_inches='tight')
    print(f"Gain comparison plot saved as {comparison_plot_filename}")
    
    plt.show()
    
    return all_data


def test_pid_with_disturbance():
    """
    Test PID response with a disturbance introduced mid-simulation
    """
    print("\nTesting PID response with disturbance...")
    
    pid = PIDController(kp=1.5, ki=0.2, kd=0.05, setpoint=10.0)
    
    dt = 0.01
    total_time = 15.0
    num_steps = int(total_time / dt)
    
    time_points = []
    measurements = []
    outputs = []
    errors = []
    
    measurement = 0.0
    
    for step in range(num_steps):
        current_time = step * dt
        
        # Introduce a disturbance at t=5 seconds
        if 5.0 <= current_time <= 6.0:
            measurement += 3.0  # Add disturbance
        
        output = pid.update(measurement, dt)
        # Simulate system response
        measurement += (output * 0.05 - 0.1 * measurement) * dt
        
        time_points.append(current_time)
        measurements.append(measurement)
        outputs.append(output)
        errors.append(pid.setpoint - measurement)
    
    # Create disturbance response plot
    fig, axes = plt.subplots(3, 1, figsize=(12, 10))
    fig.suptitle('PID Response to Disturbance at t=5s', fontsize=16)
    
    # Plot response
    axes[0].plot(time_points, measurements, label='Measurement', color='blue', linewidth=1.5)
    axes[0].plot([0, total_time], [10, 10], '--', label='Setpoint', color='red', linewidth=2)
    axes[0].axvspan(5.0, 6.0, alpha=0.3, color='yellow', label='Disturbance Period')
    axes[0].set_ylabel('Value')
    axes[0].set_title('System Response with Disturbance')
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)
    
    # Plot output
    axes[1].plot(time_points, outputs, label='Control Output', color='green', linewidth=1.5)
    axes[1].axvspan(5.0, 6.0, alpha=0.3, color='yellow', label='Disturbance Period')
    axes[1].set_ylabel('Output')
    axes[1].set_title('PID Controller Output During Disturbance')
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)
    
    # Plot error
    axes[2].plot(time_points, errors, label='Error (Setpoint - Measurement)', color='orange', linewidth=1.5)
    axes[2].axvspan(5.0, 6.0, alpha=0.3, color='yellow', label='Disturbance Period')
    axes[2].axhline(y=0, color='black', linestyle='-', alpha=0.3)
    axes[2].set_xlabel('Time (seconds)')
    axes[2].set_ylabel('Error')
    axes[2].set_title('Error During Disturbance Recovery')
    axes[2].legend()
    axes[2].grid(True, alpha=0.3)
    
    plt.tight_layout()
    
    # Save disturbance plot
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    disturbance_plot_filename = f"pid_disturbance_response_{timestamp}.png"
    plt.savefig(disturbance_plot_filename, dpi=150, bbox_inches='tight')
    print(f"Disturbance response plot saved as {disturbance_plot_filename}")
    
    plt.show()
    
    return {
        'time': time_points,
        'measurement': measurements,
        'output': outputs,
        'error': errors
    }


if __name__ == "__main__":
    print("PID Controller Convergence Test Suite")
    print("=" * 50)
    
    # Run the main convergence test
    convergence_data = test_pid_convergence_curve()
    
    # Run gain comparison test
    comparison_data = test_different_pid_gains()
    
    # Run disturbance rejection test
    disturbance_data = test_pid_with_disturbance()
    
    print("\nAll convergence tests completed successfully!")
    print("Plots have been generated and saved in the current directory.")
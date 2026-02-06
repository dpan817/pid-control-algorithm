"""
Quick test for PID Controller Convergence Visualization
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


def quick_pid_convergence_test():
    """
    Quick test to generate PID controller convergence visualization
    """
    print("Generating quick PID convergence visualization...")
    
    # Create a PID controller with example parameters
    pid = PIDController(kp=1.0, ki=0.1, kd=0.05, setpoint=10.0)
    
    # Shorter simulation parameters for quick test
    dt = 0.02  # Larger time step for fewer iterations
    total_time = 5.0  # Shorter simulation time
    num_steps = int(total_time / dt)
    
    # Arrays to store the data for plotting
    time_points = []
    setpoints = []
    measurements = []
    outputs = []
    errors = []
    
    # Initial conditions
    measurement = 0.0  # Start at 0
    
    for i in range(num_steps):
        current_time = i * dt
        
        # Update the PID controller with the current measurement
        output = pid.update(measurement, dt)
        
        # Simulate a simple first-order system response
        measurement += (output * 0.05 - 0.1 * measurement) * dt
        
        # Store the values for plotting
        time_points.append(current_time)
        setpoints.append(pid.setpoint)
        measurements.append(measurement)
        outputs.append(output)
        errors.append(pid.setpoint - measurement)
    
    print("Simulation completed. Generating plots...")
    
    # Create the plot with subplots
    fig, axes = plt.subplots(3, 1, figsize=(12, 10))
    fig.suptitle('PID Controller Convergence Analysis (Quick Test)', fontsize=16)
    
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
    plot_filename = f"quick_pid_convergence_plot_{timestamp}.png"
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
    
    return True


if __name__ == "__main__":
    print("Quick PID Controller Convergence Test")
    print("=" * 40)
    
    # Run the quick convergence test
    success = quick_pid_convergence_test()
    
    if success:
        print("\nQuick convergence test completed successfully!")
        print("Plot has been generated and saved.")
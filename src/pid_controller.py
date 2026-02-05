"""
Classic PID Controller Implementation

A proportional-integral-derivative (PID) controller is a control loop mechanism 
that uses feedback to minimize the error between a desired setpoint and a measured 
process variable.
"""

class PIDController:
    """
    A classic PID Controller class
    """
    
    def __init__(self, kp=1.0, ki=0.0, kd=0.0, setpoint=0.0):
        """
        Initialize the PID controller
        
        Args:
            kp (float): Proportional gain
            ki (float): Integral gain  
            kd (float): Derivative gain
            setpoint (float): Desired value to achieve
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        
        # Internal variables
        self._last_error = 0.0
        self._integral = 0.0
        self._last_time = None
        
    def update(self, measurement, dt=None):
        """
        Update the PID controller with a new measurement
        
        Args:
            measurement (float): Current measured value
            dt (float): Time delta since last update (optional if you want automatic calculation)
            
        Returns:
            float: Control output
        """
        import time
        
        # Calculate time delta
        current_time = time.time()
        if self._last_time is None:
            if dt is None:
                dt = 0.0
            else:
                dt = float(dt)
            # On first update, don't calculate derivative (no previous data)
            derivative_exists = False
        else:
            if dt is None:
                dt = current_time - self._last_time
            else:
                dt = float(dt)
            derivative_exists = True
        
        self._last_time = current_time
        
        # Calculate error
        error = self.setpoint - measurement
        
        # Proportional term
        proportional = self.kp * error
        
        # Integral term
        # Only integrate if we have a valid time interval
        if dt > 0:
            self._integral += error * dt
        integral = self.ki * self._integral
        
        # Derivative term
        derivative = 0.0
        if dt > 0 and derivative_exists:
            derivative_value = (error - self._last_error) / dt
            derivative = self.kd * derivative_value
        
        # Store error for next derivative calculation
        self._last_error = error
        
        # Calculate output
        output = proportional + integral + derivative
        
        return output
    
    def set_setpoint(self, setpoint):
        """Change the setpoint"""
        self.setpoint = setpoint
        
    def set_tunings(self, kp, ki, kd):
        """Change the PID tuning parameters"""
        self.kp = kp
        self.ki = ki
        self.kd = kd
        
    def reset(self):
        """Reset the PID controller internals"""
        self._last_error = 0.0
        self._integral = 0.0
        self._last_time = None


def auto_tune_ziegler_nichols(controller, plant_response_func, initial_kp=0.1):
    """
    Auto-tuning using Ziegler-Nichols method (simplified)
    This is a placeholder for a more sophisticated auto-tuning algorithm
    """
    # This is a simplified version - a full implementation would be more complex
    print("Auto-tuning using Ziegler-Nichols method...")
    # Implementation would go here
    pass


if __name__ == "__main__":
    # Example usage
    pid = PIDController(kp=1.0, ki=0.1, kd=0.05, setpoint=10.0)
    
    # Simulate a simple process
    process_value = 0.0
    print("Time\tSetpoint\tProcess\tOutput\tError")
    
    for i in range(50):
        # Get control output
        output = pid.update(process_value)
        
        # Simple process simulation (first-order system)
        process_value += output * 0.1  # Simplified process dynamics
        process_value *= 0.95  # Natural decay
        
        print(f"{i:2d}\t{pid.setpoint:8.2f}\t{process_value:8.2f}\t{output:8.2f}\t{pid.setpoint-process_value:8.2f}")
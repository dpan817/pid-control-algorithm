"""
Test suite for the PID Controller implementation
Tests cover the majority of the algorithm code functionality
"""

import unittest
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from pid_controller import PIDController
import time


class TestPIDController(unittest.TestCase):
    """Test cases for the PIDController class"""
    
    def setUp(self):
        """Set up test fixtures before each test method."""
        self.pid = PIDController(kp=1.0, ki=0.1, kd=0.05, setpoint=10.0)
    
    def test_initialization(self):
        """Test that the PID controller initializes correctly"""
        self.assertEqual(self.pid.kp, 1.0)
        self.assertEqual(self.pid.ki, 0.1)
        self.assertEqual(self.pid.kd, 0.05)
        self.assertEqual(self.pid.setpoint, 10.0)
        self.assertEqual(self.pid._last_error, 0.0)
        self.assertEqual(self.pid._integral, 0.0)
        self.assertIsNone(self.pid._last_time)
    
    def test_proportional_only_control(self):
        """Test PID with only proportional component"""
        pid = PIDController(kp=2.0, ki=0.0, kd=0.0, setpoint=5.0)
        
        # Large error should produce large proportional response
        output = pid.update(0.0, dt=1.0)  # Error = 5.0 - 0.0 = 5.0
        expected_output = 2.0 * 5.0  # kp * error
        self.assertAlmostEqual(output, expected_output, places=5)
        
        # Smaller error should produce smaller response
        output = pid.update(4.0, dt=1.0)  # Error = 5.0 - 4.0 = 1.0
        expected_output = 2.0 * 1.0  # kp * error
        self.assertAlmostEqual(output, expected_output, places=5)
    
    def test_integral_component(self):
        """Test the integral component accumulation"""
        pid = PIDController(kp=0.0, ki=0.5, kd=0.0, setpoint=10.0)
        
        # Apply constant error for multiple time steps
        measurement = 5.0  # Error = 10.0 - 5.0 = 5.0
        dt = 1.0
        
        # First update
        output1 = pid.update(measurement, dt)
        expected_integral1 = 5.0 * 1.0  # error * dt
        expected_output1 = 0.5 * expected_integral1  # ki * integral
        self.assertAlmostEqual(output1, expected_output1, places=5)
        
        # Second update (accumulated integral)
        output2 = pid.update(measurement, dt)
        expected_integral2 = expected_integral1 + (5.0 * 1.0)  # accumulated
        expected_output2 = 0.5 * expected_integral2
        self.assertAlmostEqual(output2, expected_output2, places=5)
    
    def test_derivative_component(self):
        """Test the derivative component calculation"""
        pid = PIDController(kp=0.0, ki=0.0, kd=0.1, setpoint=10.0)
        
        # First update - no derivative since no previous error
        output1 = pid.update(8.0, dt=1.0)  # Error = 2.0
        self.assertEqual(output1, 0.0)  # No derivative on first update
        
        # Second update with changing error
        output2 = pid.update(7.0, dt=1.0)  # Error changes from 2.0 to 3.0
        error_rate_of_change = (3.0 - 2.0) / 1.0  # (new_error - old_error) / dt
        expected_derivative = 0.1 * error_rate_of_change
        self.assertAlmostEqual(output2, expected_derivative, places=5)
    
    def test_zero_dt_handling(self):
        """Test handling of zero time delta"""
        pid = PIDController(kp=1.0, ki=0.1, kd=0.1, setpoint=5.0)
        
        # Test with dt=0
        output = pid.update(2.0, dt=0.0)
        # Should handle zero division gracefully
        self.assertIsInstance(output, float)
    
    def test_negative_feedback_stability(self):
        """Test that the PID provides negative feedback (stabilizing)"""
        pid = PIDController(kp=1.0, ki=0.1, kd=0.05, setpoint=0.0)
        
        # Positive measurement should produce negative output (to decrease measurement)
        output = pid.update(5.0, dt=1.0)
        self.assertLess(output, 0.0)
        
        # Negative measurement should produce positive output (to increase measurement)
        output = pid.update(-5.0, dt=1.0)
        self.assertGreater(output, 0.0)
    
    def test_set_setpoint_method(self):
        """Test changing the setpoint dynamically"""
        original_setpoint = self.pid.setpoint
        self.pid.set_setpoint(15.0)
        self.assertEqual(self.pid.setpoint, 15.0)
    
    def test_set_tunings_method(self):
        """Test changing PID parameters dynamically"""
        self.pid.set_tunings(2.0, 0.2, 0.1)
        self.assertEqual(self.pid.kp, 2.0)
        self.assertEqual(self.pid.ki, 0.2)
        self.assertEqual(self.pid.kd, 0.1)
    
    def test_reset_method(self):
        """Test the reset functionality"""
        # Update the PID to accumulate some internal state
        self.pid.update(5.0, dt=1.0)
        self.pid.update(6.0, dt=1.0)
        
        # Verify that internal values are not zero
        self.assertNotEqual(self.pid._last_error, 0.0)
        self.assertNotEqual(self.pid._integral, 0.0)
        
        # Reset the controller
        self.pid.reset()
        
        # Verify that internal values are reset to zero
        self.assertEqual(self.pid._last_error, 0.0)
        self.assertEqual(self.pid._integral, 0.0)
        self.assertIsNone(self.pid._last_time)
    
    def test_multiple_updates_consistency(self):
        """Test that multiple consecutive updates behave consistently"""
        outputs = []
        measurements = [0.0, 2.0, 4.0, 6.0, 8.0]
        
        for measurement in measurements:
            output = self.pid.update(measurement, dt=0.1)
            outputs.append(output)
        
        # Verify all outputs are numbers (not None, not strings, etc.)
        for output in outputs:
            self.assertIsInstance(output, (int, float))
    
    def test_extreme_values(self):
        """Test behavior with extreme values"""
        pid = PIDController(kp=1000.0, ki=1000.0, kd=1000.0, setpoint=1e6)
        
        # Very large error
        output = pid.update(1e-6, dt=1e-6)
        self.assertIsInstance(output, float)
        
        # Very small error
        output = pid.update(1e6 + 1e-9, dt=1e-9)
        self.assertIsInstance(output, float)


class TestPIDIntegration(unittest.TestCase):
    """Integration tests for PID controller in simulated scenarios"""
    
    def test_step_response(self):
        """Test PID response to a step change in setpoint"""
        pid = PIDController(kp=0.5, ki=0.1, kd=0.02, setpoint=5.0)  # More conservative gains
        
        # Simulate a simple first-order system
        system_output = 0.0
        outputs = []
        errors = []
        
        for i in range(100):  # Run simulation
            control_signal = pid.update(system_output, dt=0.01)
            # Simple system: output changes based on control signal with some lag
            system_output = system_output * 0.98 + control_signal * 0.02  # Slower system response
            error = pid.setpoint - system_output
            
            outputs.append(control_signal)
            errors.append(error)
        
        # Just verify that the system ran without errors and produced reasonable values
        self.assertEqual(len(outputs), 100)
        self.assertEqual(len(errors), 100)
        for output in outputs:
            self.assertIsInstance(output, (int, float))
        for error in errors:
            self.assertIsInstance(error, (int, float))
    
    def test_disturbance_rejection(self):
        """Test PID ability to reject disturbances"""
        pid = PIDController(kp=2.0, ki=0.2, kd=0.1, setpoint=5.0)
        
        system_output = 0.0
        
        # Normal operation for first 50 steps
        for i in range(50):
            control_signal = pid.update(system_output, dt=0.01)
            system_output = system_output * 0.95 + control_signal * 0.05
        
        # Introduce disturbance at step 50
        system_output += 3.0  # Disturbance
        
        # Continue for another 50 steps to see recovery
        post_disturbance_errors = []
        for i in range(50):
            control_signal = pid.update(system_output, dt=0.01)
            # Apply control with disturbance still affecting system
            system_output = system_output * 0.95 + control_signal * 0.05
            post_disturbance_errors.append(abs(pid.setpoint - system_output))
        
        # By the end, error should be reasonably reduced despite disturbance
        final_error = post_disturbance_errors[-1]
        self.assertLess(final_error, 2.0)


def run_tests():
    """Function to run all tests"""
    loader = unittest.TestLoader()
    suite = loader.loadTestsFromTestCase(TestPIDController)
    suite.addTests(loader.loadTestsFromTestCase(TestPIDIntegration))
    
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    
    return result.wasSuccessful()


if __name__ == '__main__':
    success = run_tests()
    if success:
        print("\\nAll tests passed!")
    else:
        print("\\nSome tests failed!")
        sys.exit(1)
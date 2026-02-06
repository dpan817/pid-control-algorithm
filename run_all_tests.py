"""
Test runner for the complete PID Controller test suite
"""

import subprocess
import sys
import os

def run_all_tests():
    """Run all test files for the PID controller"""
    print("Running complete PID Controller test suite...")
    print("="*50)
    
    # Run the original unit tests
    print("\n1. Running original unit tests...")
    result1 = subprocess.run([sys.executable, "tests/test_pid_controller.py"], 
                             capture_output=True, text=True)
    print(result1.stdout)
    if result1.stderr:
        print("STDERR:", result1.stderr)
    
    # Run the quick convergence test
    print("\n2. Running convergence visualization tests...")
    result2 = subprocess.run([sys.executable, "tests/test_quick_convergence.py"],
                             capture_output=True, text=True)
    print(result2.stdout)
    if result2.stderr:
        print("STDERR:", result2.stderr)
    
    # Run the full convergence test (in background since it takes longer)
    print("\n3. Running full convergence tests (non-blocking)...")
    try:
        subprocess.Popen([sys.executable, "tests/test_convergence_curves.py"])
        print("Full convergence test started in background...")
    except Exception as e:
        print(f"Could not start full convergence test: {e}")
    
    print("\n" + "="*50)
    print("Test execution completed!")
    print("- Original unit tests completed")
    print("- Quick convergence visualization completed")
    print("- Full convergence visualization started in background")


if __name__ == "__main__":
    run_all_tests()
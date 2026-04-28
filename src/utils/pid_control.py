import time
import matplotlib.pyplot as plt
import numpy as np

class PIDController:
    def __init__(self, Kp, Ki, Kd):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.previous_error = 0
        self.integral = 0
        self.position_history = []  # Store object positions for plotting
        self.time_history = []  # Store time values for plotting
        self.proportional = 0
        self.integral_term = 0
        self.derivative = 0
        self.alpha = 0.1  # Smoothing factor for derivative term
        self.filtered_derivative = 0

    def compute(self, error, dt):
        if dt <= 0.0001:
            dt = 0.001  # Set a minimum value for dt to avoid division by zero

        # Calculate PID components
        self.proportional = self.Kp * error
        self.integral += error * dt

        # Anti-windup: Clamp the integral term to prevent it from growing too large
        self.integral = max(min(self.integral, 5), -5)  # Adjust limits as needed
        self.integral_term = self.Ki * self.integral

        self.derivative = self.Kd * (error - self.previous_error) / dt

        # Debugging logs
        # print(f"error: {error}, dt: {dt}, proportional: {self.proportional}, integral: {self.integral_term}, derivative: {self.derivative}")

        # Compute PID output
        output = self.proportional + self.integral_term + self.derivative
        self.previous_error = error

        return output

    def get_pid_components(self):
        """Return the current PID components as a dictionary."""
        return {
            "P": self.proportional,
            "I": self.integral_term,
            "D": self.derivative,
        }

    def reset(self):
        """Clear integrator and derivative history (call when setpoint changes)."""
        self.integral = 0
        self.previous_error = 0
        self.filtered_derivative = 0

    def update_gains(self, Kp=None, Ki=None, Kd=None):
        """Update the PID gains dynamically."""
        if Kp is not None:
            self.Kp = Kp
        if Ki is not None:
            self.Ki = Ki
        if Kd is not None:
            self.Kd = Kd
    
    #TODO: Add a function to update the frequency and voltage of the PID controller

    def update_frequency(self, frequency):
        """Update the frequency of the PID controller."""
        self.frequency = frequency
    
    def update_voltage(self, voltage):
        """Update the voltage of the PID controller."""
        self.voltage = voltage

    def log_position(self, position):
        """Log the current position of the object."""
        self.position_history.append(position)
        self.time_history.append(time.time())





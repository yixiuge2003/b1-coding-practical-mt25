class Controller:
    def __init__(self, kp : float = 0.11, ki : float = 0.009, kd : float = 0.55):
        self.kp = kp  # Proportional gain
        self.ki = ki  # Integral gain  
        self.kd = kd  # Derivative gain
        self.dt = 1
        
        # Controller state
        self.integral = 0.0
        self.previous_error = 0.0
        self.raw_derivative = 0.0
        
    def get_action(self, current_depth: float, current_reference: float):

        error = current_reference - current_depth

        # Proportional term
        p_term = self.kp * error
        
        # Integral term with anti-windup
        self.integral += error * self.dt
        i_term = self.ki * self.integral
        
        # Using derivative-on-error since reference changes
        self.raw_derivative = (error - self.previous_error) / self.dt
        d_term = self.kd * self.raw_derivative
        
        # Compute control output
        control_output = p_term + i_term + d_term
        
        # Update state for next iteration
        self.previous_error = error
        
        return control_output
    
    def reset(self):
        self.integral = 0.0
        self.previous_error = 0.0
import numpy as np

from task.player import Player


class PID:
    def __init__(
        self,
        P: float,
        I: float,
        D: float,
        saturation_max=np.inf,
        saturation_min=-np.inf,
    ):
        self.P = P
        self.I = I
        self.D = D
        self.saturation_max = saturation_max
        self.saturation_min = saturation_min

        ###############################################
        # You can initialize accumulators or temporary
        # variables here.
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, error: float, dt: float):
        self.integral += error * dt
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0
        self.prev_error = error
        output = self.P * error + self.I * self.integral + self.D * derivative

        output = np.clip(output, self.saturation_min, self.saturation_max)
        return output


class PIDPlayer(Player):
    def __init__(self):
        self.name = "PID"
        self.alpha = 200
        self.anim_id = 1
        super().__init__()

        self.thruster_amplitude *= 3
        self.diff_amplitude *= 3

        ###############################################
        # You can tune PID parameters here.
        # I provided some good values, but feel
        # free to tune them yourself for better
        # performance!
        ###############################################
        # cascade 1
        self.x_pid = PID(0.2 / 3, 0, 0.2, 25, -25)
        self.angle_pid = PID(0.02 / 3, 0, 0.01 / 3, 1, -1)
        # cascade 2
        self.y_pid = PID(2.5 / 3, 0, 1.5 / 3, 100, -100)
        self.y_speed_pid = PID(1 / 3, 0, 0, 1, -1)
        ###############################################

    def act(self, obs):
        thruster_left = self.thruster_mean
        thruster_right = self.thruster_mean

        # Input data: x_target - balloon X coordinate
        #             y_target - balloon Y coordinate
        #             x_drone - drone X coordinate
        #             y_drone - drone Y coordinate
        #             y_drone_speed - drone Y speed
        #             drone_angle - drone's pitch angle (\theta)
        (
            x_target,
            y_target,
            x_drone,
            y_drone,
            _,
            y_drone_speed,
            drone_angle,
            _,
        ) = obs

        error_y = y_target - y_drone
        y_drone_speed_setpoint = self.y_pid.compute(error_y, self.dt)
        error_y_drone_speed = y_drone_speed - y_drone_speed_setpoint
        thrust_0 = self.y_speed_pid.compute(error_y_drone_speed, self.dt)

        error_x = x_drone - x_target
        angle_setpoint = self.x_pid.compute(error_x, self.dt)
        error_angle = drone_angle - angle_setpoint
        thrust_1 = self.angle_pid.compute(error_angle, self.dt)

        # calculating motor thrusts
        thruster_left += thrust_0 * self.thruster_amplitude
        thruster_right += thrust_0 * self.thruster_amplitude

        thruster_left += thrust_1 * self.diff_amplitude
        thruster_right -= thrust_1 * self.diff_amplitude

        return thruster_left, thruster_right

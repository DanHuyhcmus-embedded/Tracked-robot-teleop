# -*- coding: utf-8 -*-
"""Control mode logic (Manual, Straight Assist, Angle Control) for tracked_robot_teleop."""

from __future__ import division

import math

MODE_MANUAL = 1
MODE_STRAIGHT_ASSIST = 2
MODE_ANGLE_CONTROL = 3

MODE_NAMES = {
    MODE_MANUAL: "MANUAL",
    MODE_STRAIGHT_ASSIST: "STRAIGHT_ASSIST",
    MODE_ANGLE_CONTROL: "ANGLE_CONTROL",
}


def clamp(val, lo, hi):
    """Clamp `val` to [lo, hi]."""
    return max(lo, min(hi, val))


def wrap_angle_180(angle_deg):
    """Wrap angle in degrees to [-180.0, 180.0)."""
    return (angle_deg + 180.0) % 360.0 - 180.0


def encoder_ticks_to_delta_deg(d_left_ticks, d_right_ticks, ticks_per_meter, track_width_m):
    """Convert differential encoder tick increments to yaw change in degrees (CCW positive)."""
    if ticks_per_meter <= 0.0 or track_width_m <= 0.0:
        return None
    d_left_m = d_left_ticks / ticks_per_meter
    d_right_m = d_right_ticks / ticks_per_meter
    d_theta_rad = (d_right_m - d_left_m) / track_width_m
    return math.degrees(d_theta_rad)


class StraightAssistController(object):
    """Mode 2: Heading-hold assist using MPU6050 yaw when driving forward/backward."""

    def __init__(
        self,
        kp=0.025,
        ki=0.0,
        kd=0.004,
        max_correction=0.35,
        integral_max=50.0,
        linear_deadband=0.05,
        angular_deadband=0.05,
    ):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.max_correction = float(max_correction)
        self.integral_max = float(integral_max)
        self.linear_deadband = float(linear_deadband)
        self.angular_deadband = float(angular_deadband)

        self.target_yaw_deg = 0.0
        self.integral = 0.0
        self.was_turning = False
        self.was_moving = False

    def reset(self, current_yaw_deg):
        """Lock current yaw as target heading and clear controller state."""
        self.target_yaw_deg = float(current_yaw_deg)
        self.integral = 0.0
        self.was_turning = False
        self.was_moving = False

    def compute(self, linear, angular, current_yaw_deg, gyro_z_dps, dt):
        """Return effective normalized angular command for differential drive."""
        if abs(angular) > self.angular_deadband:
            # Suspend heading hold while the user commands a manual turn.
            self.was_turning = True
            self.integral = 0.0
            return angular

        if self.was_turning:
            # Lock the new heading as soon as the manual turn stops.
            self.target_yaw_deg = float(current_yaw_deg)
            self.integral = 0.0
            self.was_turning = False

        if abs(linear) <= self.linear_deadband:
            self.was_moving = False
            self.integral = 0.0
            return 0.0

        if not self.was_moving:
            self.target_yaw_deg = float(current_yaw_deg)
            self.integral = 0.0
            self.was_moving = True

        # Positive yaw error = robot drifted CCW (left) -> positive angular turns CW (right).
        err_deg = wrap_angle_180(current_yaw_deg - self.target_yaw_deg)
        if dt > 0.0:
            self.integral = clamp(
                self.integral + err_deg * dt, -self.integral_max, self.integral_max
            )
        corr = (self.kp * err_deg) + (self.ki * self.integral) + (self.kd * gyro_z_dps)
        return clamp(corr, -self.max_correction, self.max_correction)


class AngleTurnController(object):
    """Mode 3: Closed-loop relative turn controller (+/-90, 180, 360 deg) with PID & timeout."""

    def __init__(
        self,
        kp=0.018,
        ki=0.001,
        kd=0.003,
        max_speed=0.65,
        min_speed=0.22,
        slowdown_deg=25.0,
        tolerance_deg=3.0,
        timeout_sec=12.0,
        integral_max=100.0,
        use_encoder_fusion=True,
        gyro_alpha=0.85,
    ):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.max_speed = float(max_speed)
        self.min_speed = float(min_speed)
        self.slowdown_deg = max(1.0, float(slowdown_deg))
        self.tolerance_deg = float(tolerance_deg)
        self.timeout_sec = float(timeout_sec)
        self.integral_max = float(integral_max)
        self.use_encoder_fusion = bool(use_encoder_fusion)
        self.gyro_alpha = clamp(float(gyro_alpha), 0.0, 1.0)

        self.active = False
        self.target_delta_deg = 0.0
        self.turned_deg = 0.0
        self.integral = 0.0
        self.start_time_sec = 0.0
        self.status = "IDLE"

    def start_turn(self, target_delta_deg, now_sec):
        """Start a relative turn (+deg = left/CCW, -deg = right/CW)."""
        self.active = True
        self.target_delta_deg = float(target_delta_deg)
        self.turned_deg = 0.0
        self.integral = 0.0
        self.start_time_sec = float(now_sec)
        self.status = "TURNING"

    def cancel(self):
        """Abort the active turn immediately."""
        if self.active:
            self.active = False
            self.status = "CANCELLED"
        return 0.0, 0.0

    def remaining_error_deg(self):
        return self.target_delta_deg - self.turned_deg

    def update(self, gyro_z_dps, dt, now_sec, encoder_delta_deg=None):
        """Advance turn controller and return (left_norm, right_norm, status)."""
        if not self.active:
            return 0.0, 0.0, self.status

        if (float(now_sec) - self.start_time_sec) > self.timeout_sec:
            self.active = False
            self.status = "TIMEOUT"
            return 0.0, 0.0, self.status

        d_gyro = float(gyro_z_dps) * max(0.0, float(dt))
        if self.use_encoder_fusion and encoder_delta_deg is not None:
            d_theta = self.gyro_alpha * d_gyro + (1.0 - self.gyro_alpha) * float(encoder_delta_deg)
        else:
            d_theta = d_gyro
        self.turned_deg += d_theta

        rem_err = self.target_delta_deg - self.turned_deg
        if abs(rem_err) <= self.tolerance_deg:
            self.active = False
            self.status = "SUCCEEDED"
            return 0.0, 0.0, self.status

        if dt > 0.0:
            self.integral = clamp(
                self.integral + rem_err * dt, -self.integral_max, self.integral_max
            )

        pid_out = (self.kp * rem_err) + (self.ki * self.integral) - (self.kd * gyro_z_dps)

        if abs(rem_err) < self.slowdown_deg:
            scale = abs(rem_err) / self.slowdown_deg
            dyn_max = self.min_speed + scale * (self.max_speed - self.min_speed)
        else:
            dyn_max = self.max_speed

        turn_norm = clamp(pid_out, -dyn_max, dyn_max)
        if 0.0 < abs(turn_norm) < self.min_speed and (turn_norm * rem_err) > 0.0:
            turn_norm = self.min_speed if turn_norm > 0.0 else -self.min_speed

        # Positive turn_norm = CCW (left) -> left wheel backward, right wheel forward
        return -turn_norm, turn_norm, self.status

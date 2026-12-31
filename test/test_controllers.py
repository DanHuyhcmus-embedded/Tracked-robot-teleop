# -*- coding: utf-8 -*-
"""Unit tests for MPU6050 driver and Mode 1/2/3 controllers."""

from __future__ import division

import math
import struct
import unittest

from tracked_robot_teleop.controllers import (
    AngleTurnController,
    StraightAssistController,
    encoder_ticks_to_delta_deg,
    wrap_angle_180,
)
from tracked_robot_teleop.mpu6050 import MPU6050


class FakeBus(object):
    """Minimal SMBus stub for testing MPU6050 without hardware."""

    def __init__(self, who_am_i=0x68, gz_raw=0):
        self.who_am_i = who_am_i
        self.gz_raw = gz_raw
        self.writes = []

    def write_byte_data(self, addr, reg, val):
        self.writes.append((addr, reg, val))

    def read_i2c_block_data(self, addr, reg, length):
        if reg == MPU6050.REG_WHO_AM_I and length == 1:
            return [self.who_am_i]
        if reg == MPU6050.REG_ACCEL_XOUT_H and length == 14:
            raw = struct.pack(">hhhhhhh", 0, 0, 16384, 0, 0, 0, self.gz_raw)
            return list(bytearray(raw))
        raise ValueError("Unexpected read reg=0x%02X len=%d" % (reg, length))


class TestMPU6050(unittest.TestCase):
    def test_init_and_calibrate_and_read(self):
        # 131 LSB = 2.0 deg/s at +/-500 dps (65.5 LSB/(deg/s))
        bus = FakeBus(who_am_i=0x68, gz_raw=131)
        mpu = MPU6050(bus, address=0x68, invert_z=False, deadband_dps=0.3)
        mpu.init()
        self.assertTrue(mpu.initialized)

        bias = mpu.calibrate_gyro(samples=5, delay_sec=0.0)
        self.assertAlmostEqual(bias[2], 2.0, places=3)

        # Stationary after calibration -> deadband zeroes out residual
        accel, gyro = mpu.read_scaled(calibrated=True)
        self.assertAlmostEqual(accel[2], MPU6050.GRAVITY_MPS2, places=3)
        self.assertEqual(gyro[2], 0.0)

        # Rotate at +10 deg/s above bias -> gz_raw = 655 + 131 = 786
        bus.gz_raw = 786
        _accel, gyro = mpu.read_scaled(calibrated=True)
        self.assertAlmostEqual(gyro[2], 10.0, places=2)


class TestStraightAssist(unittest.TestCase):
    def test_forward_and_backward_heading_hold(self):
        ctrl = StraightAssistController(kp=0.05, ki=0.0, kd=0.0, max_correction=0.4)
        ctrl.reset(0.0)

        # Start moving forward at yaw=0.0 to lock heading
        ctrl.compute(linear=0.6, angular=0.0, current_yaw_deg=0.0, gyro_z_dps=0.0, dt=0.04)
        # Drifted +4 deg left while moving forward -> positive angular corr (turns right)
        corr_fwd = ctrl.compute(linear=0.6, angular=0.0, current_yaw_deg=4.0, gyro_z_dps=0.0, dt=0.04)
        self.assertGreater(corr_fwd, 0.0)

        # Drifted -4 deg right while reversing -> negative angular corr (turns left)
        corr_rev = ctrl.compute(linear=-0.6, angular=0.0, current_yaw_deg=-4.0, gyro_z_dps=0.0, dt=0.04)
        self.assertLess(corr_rev, 0.0)

    def test_suspend_on_manual_turn_and_relock_target(self):
        ctrl = StraightAssistController(kp=0.05, ki=0.0, kd=0.0)
        ctrl.reset(0.0)

        # Start driving straight at 0 deg
        ctrl.compute(linear=0.5, angular=0.0, current_yaw_deg=0.0, gyro_z_dps=0.0, dt=0.04)

        # User turns manually -> assist suspended, passes through user angular command
        out = ctrl.compute(linear=0.5, angular=0.4, current_yaw_deg=25.0, gyro_z_dps=-30.0, dt=0.04)
        self.assertAlmostEqual(out, 0.4)

        # User releases turn at 42 deg -> target relocked to 42 deg, error is 0
        out2 = ctrl.compute(linear=0.5, angular=0.0, current_yaw_deg=42.0, gyro_z_dps=0.0, dt=0.04)
        self.assertAlmostEqual(ctrl.target_yaw_deg, 42.0)
        self.assertAlmostEqual(out2, 0.0)


class TestAngleTurnController(unittest.TestCase):
    def _simulate_turn(self, target_deg, use_enc=False):
        ctrl = AngleTurnController(
            kp=0.02,
            ki=0.001,
            kd=0.002,
            max_speed=0.7,
            min_speed=0.22,
            slowdown_deg=25.0,
            tolerance_deg=3.0,
            timeout_sec=12.0,
            use_encoder_fusion=use_enc,
            gyro_alpha=0.85,
        )
        t = 0.0
        dt = 0.04
        ctrl.start_turn(target_deg, t)
        speeds = []
        for _ in range(300):
            t += dt
            # Simple plant: angular velocity proportional to (right - left)
            l_cmd, r_cmd, status = ctrl.update(
                gyro_z_dps=(speeds[-1] if speeds else 0.0),
                dt=dt,
                now_sec=t,
                encoder_delta_deg=(speeds[-1] * dt if use_enc and speeds else None),
            )
            if status != "TURNING":
                return status, ctrl.turned_deg, speeds
            omega_dps = (r_cmd - l_cmd) * 90.0
            speeds.append(omega_dps)
        return ctrl.status, ctrl.turned_deg, speeds

    def test_turns_90_180_360_left_and_right(self):
        for target in (90.0, -90.0, 180.0, -180.0, 360.0, -360.0):
            status, turned, speeds = self._simulate_turn(target)
            self.assertEqual(status, "SUCCEEDED", msg="Failed for target=%s" % target)
            self.assertLessEqual(abs(target - turned), 3.0)
            # Verify deceleration near target (peak speed > final speed)
            self.assertGreater(max(abs(s) for s in speeds), abs(speeds[-1]))

    def test_encoder_fusion(self):
        d_deg = encoder_ticks_to_delta_deg(-100, 100, ticks_per_meter=1000.0, track_width_m=0.4)
        expected = math.degrees(0.2 / 0.4)
        self.assertAlmostEqual(d_deg, expected, places=4)

        status, turned, _ = self._simulate_turn(90.0, use_enc=True)
        self.assertEqual(status, "SUCCEEDED")
        self.assertLessEqual(abs(90.0 - turned), 3.0)

    def test_timeout_and_cancel(self):
        ctrl = AngleTurnController(timeout_sec=1.0)
        ctrl.start_turn(90.0, 0.0)
        _l, _r, status = ctrl.update(gyro_z_dps=0.0, dt=0.04, now_sec=1.5)
        self.assertEqual(status, "TIMEOUT")
        self.assertFalse(ctrl.active)

        ctrl.start_turn(180.0, 2.0)
        l, r = ctrl.cancel()
        self.assertEqual((l, r), (0.0, 0.0))
        self.assertEqual(ctrl.status, "CANCELLED")
        self.assertFalse(ctrl.active)

    def test_wrap_angle(self):
        self.assertAlmostEqual(wrap_angle_180(190.0), -170.0)
        self.assertAlmostEqual(wrap_angle_180(-190.0), 170.0)


if __name__ == "__main__":
    unittest.main()

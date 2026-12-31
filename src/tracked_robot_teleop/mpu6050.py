# -*- coding: utf-8 -*-
"""I2C driver for MPU6050 6-axis IMU using smbus2."""

from __future__ import division

import math
import struct
import time

try:
    from smbus2 import i2c_msg
except ImportError:  # Allows importing/testing without smbus2 installed
    i2c_msg = None


class MPU6050(object):
    """Minimal, deterministic MPU6050 I2C reader with startup gyro Z bias calibration."""

    REG_SMPLRT_DIV = 0x19
    REG_CONFIG = 0x1A
    REG_GYRO_CONFIG = 0x1B
    REG_ACCEL_CONFIG = 0x1C
    REG_ACCEL_XOUT_H = 0x3B
    REG_PWR_MGMT_1 = 0x6B
    REG_WHO_AM_I = 0x75

    # FS_SEL = 1 -> +/- 500 deg/s (65.5 LSB / (deg/s))
    GYRO_FS_500 = 0x08
    GYRO_SCALE_500 = 65.5

    # AFS_SEL = 0 -> +/- 2g (16384.0 LSB / g)
    ACCEL_FS_2G = 0x00
    ACCEL_SCALE_2G = 16384.0

    GRAVITY_MPS2 = 9.80665

    def __init__(self, bus, address=0x68, invert_z=False, deadband_dps=0.3):
        self.bus = bus
        self.address = int(address)
        self.invert_z = bool(invert_z)
        self.deadband_dps = float(deadband_dps)
        self.gyro_bias_dps = [0.0, 0.0, 0.0]
        self.initialized = False

    def _write_reg(self, reg, val):
        if i2c_msg is not None:
            self.bus.i2c_rdwr(i2c_msg.write(self.address, [reg, val]))
        else:
            self.bus.write_byte_data(self.address, reg, val)

    def _read_bytes(self, reg, length):
        if i2c_msg is not None:
            w = i2c_msg.write(self.address, [reg])
            r = i2c_msg.read(self.address, length)
            self.bus.i2c_rdwr(w, r)
            return bytes(bytearray(list(r)))
        return bytes(bytearray(self.bus.read_i2c_block_data(self.address, reg, length)))

    def init(self):
        """Wake up MPU6050 and configure DLPF, accel (+/-2g), and gyro (+/-500 dps)."""
        who = ord(self._read_bytes(self.REG_WHO_AM_I, 1)[0:1])
        if who not in (0x68, 0x69, 0x70, 0x71):
            raise IOError("Unexpected MPU6050 WHO_AM_I=0x%02X at 0x%02X" % (who, self.address))

        # Clock source: PLL with X-axis gyro reference
        self._write_reg(self.REG_PWR_MGMT_1, 0x01)
        time.sleep(0.05)
        # DLPF_CFG = 3 (~44 Hz accel / ~42 Hz gyro bandwidth)
        self._write_reg(self.REG_CONFIG, 0x03)
        # Sample rate = 1 kHz / (1 + 9) = 100 Hz
        self._write_reg(self.REG_SMPLRT_DIV, 9)
        self._write_reg(self.REG_GYRO_CONFIG, self.GYRO_FS_500)
        self._write_reg(self.REG_ACCEL_CONFIG, self.ACCEL_FS_2G)
        self.initialized = True

    def read_raw(self):
        """Return raw (ax, ay, az, temp, gx, gy, gz) signed 16-bit ints."""
        raw = self._read_bytes(self.REG_ACCEL_XOUT_H, 14)
        return struct.unpack(">hhhhhhh", raw)

    def read_scaled(self, calibrated=True):
        """Return ((ax_mps2, ay_mps2, az_mps2), (gx_dps, gy_dps, gz_dps))."""
        ax, ay, az, _temp, gx, gy, gz = self.read_raw()
        accel = (
            (ax / self.ACCEL_SCALE_2G) * self.GRAVITY_MPS2,
            (ay / self.ACCEL_SCALE_2G) * self.GRAVITY_MPS2,
            (az / self.ACCEL_SCALE_2G) * self.GRAVITY_MPS2,
        )
        gx_dps = gx / self.GYRO_SCALE_500
        gy_dps = gy / self.GYRO_SCALE_500
        gz_dps = gz / self.GYRO_SCALE_500

        if calibrated:
            gx_dps -= self.gyro_bias_dps[0]
            gy_dps -= self.gyro_bias_dps[1]
            gz_dps -= self.gyro_bias_dps[2]

        if self.invert_z:
            gz_dps = -gz_dps

        if calibrated and abs(gz_dps) < self.deadband_dps:
            gz_dps = 0.0

        return accel, (gx_dps, gy_dps, gz_dps)

    def calibrate_gyro(self, samples=100, delay_sec=0.005):
        """Measure stationary gyro bias over `samples` readings."""
        sum_x = 0.0
        sum_y = 0.0
        sum_z = 0.0
        valid = 0
        for _ in range(int(samples)):
            try:
                _ax, _ay, _az, _t, gx, gy, gz = self.read_raw()
                sum_x += gx / self.GYRO_SCALE_500
                sum_y += gy / self.GYRO_SCALE_500
                sum_z += gz / self.GYRO_SCALE_500
                valid += 1
            except Exception:
                pass
            if delay_sec > 0.0:
                time.sleep(delay_sec)

        if valid == 0:
            raise IOError("Failed to read samples from MPU6050 during calibration")

        self.gyro_bias_dps = [sum_x / valid, sum_y / valid, sum_z / valid]
        return tuple(self.gyro_bias_dps)

    @staticmethod
    def dps_to_rads(dps):
        return math.radians(dps)

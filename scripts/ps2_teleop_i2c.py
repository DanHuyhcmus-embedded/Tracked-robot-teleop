#!/usr/bin/env python
# -*- coding: utf-8 -*-

"""ROS1 node bridging ps2_driver (/joy, /ps2/status) and MPU6050 to Arduino I2C slaves."""

from __future__ import division

import math
import struct
import rospy
from sensor_msgs.msg import Imu, Joy
from std_msgs.msg import Bool, Float32, Int32, String
from smbus2 import SMBus, i2c_msg

from tracked_robot_teleop.controllers import (
    MODE_ANGLE_CONTROL,
    MODE_MANUAL,
    MODE_NAMES,
    MODE_STRAIGHT_ASSIST,
    AngleTurnController,
    StraightAssistController,
    clamp,
    encoder_ticks_to_delta_deg,
    wrap_angle_180,
)
from tracked_robot_teleop.mpu6050 import MPU6050

CMD_STOP = 0x00
CMD_SET_VEL = 0x01
TELEMETRY_LEN = 9  # int32 position + int16 velocity + int16 pwm + uint8 xor_chk

# Standardized ps2_driver button indices:
# [Cross, Circle, Square, Triangle, L1, R1, L2, R2, Select, Start, L3, R3, Up, Down, Left, Right]
BTN_CROSS = 0
BTN_CIRCLE = 1
BTN_SQUARE = 2
BTN_TRIANGLE = 3
BTN_L1 = 4
BTN_R1 = 5
BTN_SELECT = 8
BTN_START = 9
BTN_UP = 12
BTN_DOWN = 13
BTN_LEFT = 14
BTN_RIGHT = 15


def xor_checksum(data):
    """Compute 1-byte XOR checksum over a sequence of uint8 values."""
    chk = 0
    for b in data:
        chk ^= b
    return chk


class PS2TeleopI2C(object):
    """Converts PS2 joystick + MPU6050 + optional encoders into left/right I2C velocity commands."""

    def __init__(self):
        self.i2c_bus = rospy.get_param("~i2c_bus", 1)
        self.addr_left = rospy.get_param("~addr_left", 0x08)
        self.addr_right = rospy.get_param("~addr_right", 0x09)
        self.max_vel = int(rospy.get_param("~max_vel_ticks_s", 1500))
        self.send_rate_hz = float(rospy.get_param("~send_rate_hz", 30.0))
        self.joy_timeout_sec = float(rospy.get_param("~joy_timeout_sec", 0.5))
        self.invert_angular = bool(rospy.get_param("~invert_angular", False))

        # MPU6050 parameters
        self.mpu_enabled = bool(rospy.get_param("~mpu_enabled", True))
        self.mpu_addr = int(rospy.get_param("~mpu_addr", 0x68))
        self.invert_gyro_z = bool(rospy.get_param("~invert_gyro_z", False))
        self.gyro_deadband_dps = float(rospy.get_param("~gyro_deadband_dps", 0.3))
        self.calib_samples = int(rospy.get_param("~mpu_calib_samples", 100))

        # Encoder fusion parameters (for Mode 3)
        self.use_encoder_fusion = bool(rospy.get_param("~use_encoder_fusion", True))
        self.ticks_per_meter = float(rospy.get_param("~ticks_per_meter", 0.0))
        self.track_width_m = float(rospy.get_param("~track_width_m", 0.0))
        self.gyro_fusion_alpha = float(rospy.get_param("~gyro_fusion_alpha", 0.85))

        self.straight_ctrl = StraightAssistController(
            kp=rospy.get_param("~straight_kp", 0.025),
            ki=rospy.get_param("~straight_ki", 0.0),
            kd=rospy.get_param("~straight_kd", 0.004),
            max_correction=rospy.get_param("~straight_max_corr", 0.35),
        )
        self.angle_ctrl = AngleTurnController(
            kp=rospy.get_param("~angle_kp", 0.018),
            ki=rospy.get_param("~angle_ki", 0.001),
            kd=rospy.get_param("~angle_kd", 0.003),
            max_speed=rospy.get_param("~angle_max_speed", 0.65),
            min_speed=rospy.get_param("~angle_min_speed", 0.22),
            slowdown_deg=rospy.get_param("~angle_slowdown_deg", 25.0),
            tolerance_deg=rospy.get_param("~angle_tolerance_deg", 3.0),
            timeout_sec=rospy.get_param("~angle_timeout_sec", 12.0),
            use_encoder_fusion=self.use_encoder_fusion,
            gyro_alpha=self.gyro_fusion_alpha,
        )

        self.bus = SMBus(self.i2c_bus)
        self.mpu = None
        self.imu_ok = False
        if self.mpu_enabled:
            self._init_mpu()

        default_mode = int(rospy.get_param("~default_mode", MODE_MANUAL))
        if default_mode not in MODE_NAMES:
            default_mode = MODE_MANUAL
        if default_mode != MODE_MANUAL and not self.imu_ok:
            rospy.logwarn("IMU unavailable; falling back to MODE_MANUAL.")
            default_mode = MODE_MANUAL
        self.mode = default_mode

        self.connected = False
        self.estop = False
        self.last_joy_time = rospy.Time(0)
        self.linear_cmd = 0.0
        self.angular_cmd = 0.0
        self.prev_buttons = []

        self.yaw_deg = 0.0
        self.last_gyro_z_dps = 0.0
        self.last_loop_time = rospy.Time.now()
        self.prev_enc_left = None
        self.prev_enc_right = None

        self.pub_imu = rospy.Publisher("/imu/data_raw", Imu, queue_size=10)
        self.pub_mode = rospy.Publisher("/teleop/mode", String, queue_size=5, latch=True)
        self.pub_yaw = rospy.Publisher("/teleop/yaw_deg", Float32, queue_size=10)

        self.sub_status = rospy.Subscriber("/ps2/status", Bool, self.status_cb, queue_size=1)
        self.sub_joy = rospy.Subscriber("/joy", Joy, self.joy_cb, queue_size=1)
        self.sub_set_mode = rospy.Subscriber("/teleop/set_mode", Int32, self.set_mode_cb, queue_size=1)
        self.sub_angle_cmd = rospy.Subscriber("/teleop/angle_cmd", Float32, self.angle_cmd_cb, queue_size=1)

        self._publish_mode()
        rospy.loginfo(
            "ps2_teleop_i2c started (bus=%d, left=0x%02X, right=0x%02X, imu_ok=%s, mode=%s)",
            self.i2c_bus,
            self.addr_left,
            self.addr_right,
            self.imu_ok,
            MODE_NAMES[self.mode],
        )

    def _init_mpu(self):
        try:
            self.mpu = MPU6050(
                self.bus,
                address=self.mpu_addr,
                invert_z=self.invert_gyro_z,
                deadband_dps=self.gyro_deadband_dps,
            )
            self.mpu.init()
            rospy.loginfo("Calibrating MPU6050 gyro (%d samples) - keep robot still...", self.calib_samples)
            bias = self.mpu.calibrate_gyro(samples=self.calib_samples, delay_sec=0.005)
            self.imu_ok = True
            rospy.loginfo("MPU6050 ready at 0x%02X (gyro bias dps: %.3f, %.3f, %.3f)",
                          self.mpu_addr, bias[0], bias[1], bias[2])
        except Exception as err:
            self.imu_ok = False
            rospy.logwarn("MPU6050 init failed (0x%02X): %s. Only Mode 1 (Manual) available.",
                          self.mpu_addr, err)

    def _publish_mode(self):
        self.pub_mode.publish(String(data=MODE_NAMES[self.mode]))

    def _set_mode(self, new_mode):
        if new_mode not in MODE_NAMES:
            return
        if new_mode != MODE_MANUAL and not self.imu_ok:
            rospy.logwarn("Cannot switch to %s: MPU6050 not available.", MODE_NAMES[new_mode])
            return
        if new_mode == self.mode:
            return
        if self.mode == MODE_ANGLE_CONTROL and self.angle_ctrl.active:
            self.angle_ctrl.cancel()
        self.mode = new_mode
        if self.mode == MODE_STRAIGHT_ASSIST:
            self.straight_ctrl.reset(self.yaw_deg)
        self._publish_mode()
        rospy.loginfo("Switched mode -> %s", MODE_NAMES[self.mode])

    def _button_rising(self, buttons, idx):
        if idx >= len(buttons):
            return False
        prev = self.prev_buttons[idx] if idx < len(self.prev_buttons) else 0
        return buttons[idx] == 1 and prev == 0

    def set_mode_cb(self, msg):
        self._set_mode(int(msg.data))

    def angle_cmd_cb(self, msg):
        if not self.imu_ok:
            rospy.logwarn("Ignoring /teleop/angle_cmd: MPU6050 not available.")
            return
        if self.mode != MODE_ANGLE_CONTROL:
            self._set_mode(MODE_ANGLE_CONTROL)
        self._start_angle_turn(float(msg.data))

    def _start_angle_turn(self, delta_deg):
        now_sec = rospy.Time.now().to_sec()
        self.prev_enc_left = None
        self.prev_enc_right = None
        self.angle_ctrl.start_turn(delta_deg, now_sec)
        rospy.loginfo("Mode 3: Starting angle turn %.1f deg", delta_deg)

    def status_cb(self, msg):
        self.connected = bool(msg.data)
        if not self.connected:
            self.linear_cmd = 0.0
            self.angular_cmd = 0.0
            if self.angle_ctrl.active:
                self.angle_ctrl.cancel()
            self.send_stop_both()

    def joy_cb(self, msg):
        self.last_joy_time = rospy.Time.now()
        if len(msg.axes) < 3:
            return

        buttons = list(msg.buttons)

        # Hold Cross (buttons[0]) for immediate emergency stop & cancel Mode 3 turn
        if len(buttons) > BTN_CROSS and buttons[BTN_CROSS] == 1:
            self.estop = True
            self.linear_cmd = 0.0
            self.angular_cmd = 0.0
            if self.angle_ctrl.active:
                self.angle_ctrl.cancel()
                rospy.loginfo("Mode 3: Cancelled by PS2 Cross button.")
            self.prev_buttons = buttons
            return
        self.estop = False

        # Select: toggle Straight Assist (Mode 1 <-> Mode 2)
        if self._button_rising(buttons, BTN_SELECT):
            if self.mode == MODE_STRAIGHT_ASSIST:
                self._set_mode(MODE_MANUAL)
            else:
                self._set_mode(MODE_STRAIGHT_ASSIST)

        # Start: toggle Angle Control (Mode 3 <-> Mode 1)
        if self._button_rising(buttons, BTN_START):
            if self.mode == MODE_ANGLE_CONTROL:
                self._set_mode(MODE_MANUAL)
            else:
                self._set_mode(MODE_ANGLE_CONTROL)

        linear = float(msg.axes[1])
        angular = float(-msg.axes[2] if self.invert_angular else msg.axes[2])
        self.linear_cmd = linear
        self.angular_cmd = angular

        if self.mode == MODE_ANGLE_CONTROL:
            # Joystick movement cancels active angle turn
            if self.angle_ctrl.active and (abs(linear) > 0.25 or abs(angular) > 0.25):
                self.angle_ctrl.cancel()
                rospy.loginfo("Mode 3: Cancelled by PS2 joystick input.")
            else:
                # Hold R1 to turn right for 180/360; default is left (+deg)
                r1_held = len(buttons) > BTN_R1 and buttons[BTN_R1] == 1
                sign = -1.0 if r1_held else 1.0
                if self._button_rising(buttons, BTN_LEFT) or self._button_rising(buttons, BTN_SQUARE):
                    self._start_angle_turn(90.0)
                elif self._button_rising(buttons, BTN_RIGHT) or self._button_rising(buttons, BTN_CIRCLE):
                    self._start_angle_turn(-90.0)
                elif self._button_rising(buttons, BTN_UP) or self._button_rising(buttons, BTN_TRIANGLE):
                    self._start_angle_turn(sign * 180.0)
                elif self._button_rising(buttons, BTN_DOWN):
                    self._start_angle_turn(sign * 360.0)

        self.prev_buttons = buttons

    def read_encoder_pos(self, addr):
        """Read TelemetryPacket from Arduino slave; return encoder position or None."""
        try:
            rd = i2c_msg.read(addr, TELEMETRY_LEN)
            self.bus.i2c_rdwr(rd)
            raw = list(rd)
            if len(raw) != TELEMETRY_LEN or raw[8] != xor_checksum(raw[:8]):
                return None
            pos, _vel, _pwm = struct.unpack("<ihh", bytearray(raw[:8]))
            return pos
        except Exception:
            return None

    def _read_encoder_delta_deg(self):
        if not self.use_encoder_fusion or self.ticks_per_meter <= 0.0 or self.track_width_m <= 0.0:
            return None
        pos_l = self.read_encoder_pos(self.addr_left)
        pos_r = self.read_encoder_pos(self.addr_right)
        if pos_l is None or pos_r is None:
            return None
        if self.prev_enc_left is None or self.prev_enc_right is None:
            self.prev_enc_left = pos_l
            self.prev_enc_right = pos_r
            return None
        d_l = pos_l - self.prev_enc_left
        d_r = pos_r - self.prev_enc_right
        self.prev_enc_left = pos_l
        self.prev_enc_right = pos_r
        return encoder_ticks_to_delta_deg(d_l, d_r, self.ticks_per_meter, self.track_width_m)

    def _update_imu(self, now, dt):
        if not self.imu_ok:
            return
        try:
            accel, gyro_dps = self.mpu.read_scaled(calibrated=True)
            self.last_gyro_z_dps = gyro_dps[2]
            if 0.0 < dt < 0.5:
                self.yaw_deg = wrap_angle_180(self.yaw_deg + self.last_gyro_z_dps * dt)

            imu_msg = Imu()
            imu_msg.header.stamp = now
            imu_msg.header.frame_id = "imu_link"
            imu_msg.linear_acceleration.x = accel[0]
            imu_msg.linear_acceleration.y = accel[1]
            imu_msg.linear_acceleration.z = accel[2]
            imu_msg.angular_velocity.x = math.radians(gyro_dps[0])
            imu_msg.angular_velocity.y = math.radians(gyro_dps[1])
            imu_msg.angular_velocity.z = math.radians(gyro_dps[2])
            self.pub_imu.publish(imu_msg)
            self.pub_yaw.publish(Float32(data=self.yaw_deg))
        except Exception as err:
            rospy.logwarn_throttle(2.0, "MPU6050 read error: %s", err)

    def send_vel(self, addr, vel):
        vel = max(-32767, min(32767, int(vel)))
        payload = bytearray(struct.pack("<Bh", CMD_SET_VEL, vel))
        chk = xor_checksum(payload)
        packet = list(payload) + [chk]
        try:
            self.bus.i2c_rdwr(i2c_msg.write(addr, packet))
        except Exception as err:
            rospy.logwarn_throttle(2.0, "I2C write error (0x%02X): %s", addr, err)

    def send_stop(self, addr):
        try:
            self.bus.i2c_rdwr(i2c_msg.write(addr, [CMD_STOP]))
        except Exception as err:
            rospy.logwarn_throttle(2.0, "I2C stop error (0x%02X): %s", addr, err)

    def send_stop_both(self):
        self.send_stop(self.addr_left)
        self.send_stop(self.addr_right)

    def spin(self):
        rate = rospy.Rate(self.send_rate_hz)
        self.last_loop_time = rospy.Time.now()
        try:
            while not rospy.is_shutdown():
                now = rospy.Time.now()
                dt = (now - self.last_loop_time).to_sec()
                self.last_loop_time = now

                self._update_imu(now, dt)

                timed_out = (now - self.last_joy_time).to_sec() > self.joy_timeout_sec
                if not self.connected or self.estop or timed_out:
                    if self.angle_ctrl.active:
                        self.angle_ctrl.cancel()
                    self.send_stop_both()
                elif self.mode == MODE_ANGLE_CONTROL:
                    if self.angle_ctrl.active:
                        enc_d = self._read_encoder_delta_deg()
                        l_norm, r_norm, status = self.angle_ctrl.update(
                            self.last_gyro_z_dps, dt, now.to_sec(), encoder_delta_deg=enc_d
                        )
                        if status in ("SUCCEEDED", "TIMEOUT", "CANCELLED"):
                            rospy.loginfo(
                                "Mode 3 finished (%s): target=%.1f, turned=%.1f deg",
                                status,
                                self.angle_ctrl.target_delta_deg,
                                self.angle_ctrl.turned_deg,
                            )
                            self.send_stop_both()
                        else:
                            self.send_vel(self.addr_left, int(round(l_norm * self.max_vel)))
                            self.send_vel(self.addr_right, int(round(r_norm * self.max_vel)))
                    else:
                        self.send_stop_both()
                else:
                    eff_angular = self.angular_cmd
                    if self.mode == MODE_STRAIGHT_ASSIST and self.imu_ok:
                        eff_angular = self.straight_ctrl.compute(
                            self.linear_cmd,
                            self.angular_cmd,
                            self.yaw_deg,
                            self.last_gyro_z_dps,
                            dt,
                        )
                    left_norm = clamp(self.linear_cmd + eff_angular, -1.0, 1.0)
                    right_norm = clamp(self.linear_cmd - eff_angular, -1.0, 1.0)
                    self.send_vel(self.addr_left, int(round(left_norm * self.max_vel)))
                    self.send_vel(self.addr_right, int(round(right_norm * self.max_vel)))

                rate.sleep()
        finally:
            self.send_stop_both()
            self.bus.close()


if __name__ == "__main__":
    rospy.init_node("ps2_teleop_i2c")
    node = PS2TeleopI2C()
    node.spin()

#!/usr/bin/env python
# -*- coding: utf-8 -*-

"""ROS1 node bridging ps2_driver (/joy, /ps2/status) to Arduino I2C slaves."""

import struct
import rospy
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool
from smbus2 import SMBus, i2c_msg

CMD_STOP = 0x00
CMD_SET_VEL = 0x01


def xor_checksum(data):
    """Compute 1-byte XOR checksum over a sequence of uint8 values."""
    chk = 0
    for b in data:
        chk ^= b
    return chk


class PS2TeleopI2C(object):
    """Converts PS2 joystick axes into left/right I2C velocity commands."""

    def __init__(self):
        self.i2c_bus = rospy.get_param("~i2c_bus", 1)
        self.addr_left = rospy.get_param("~addr_left", 0x08)
        self.addr_right = rospy.get_param("~addr_right", 0x09)
        self.max_vel = int(rospy.get_param("~max_vel_ticks_s", 1500))
        self.send_rate_hz = float(rospy.get_param("~send_rate_hz", 25.0))
        self.joy_timeout_sec = float(rospy.get_param("~joy_timeout_sec", 0.5))
        self.invert_angular = bool(rospy.get_param("~invert_angular", False))

        self.bus = SMBus(self.i2c_bus)
        self.connected = False
        self.estop = False
        self.last_joy_time = rospy.Time(0)
        self.v_left = 0
        self.v_right = 0

        self.sub_status = rospy.Subscriber(
            "/ps2/status", Bool, self.status_cb, queue_size=1
        )
        self.sub_joy = rospy.Subscriber(
            "/joy", Joy, self.joy_cb, queue_size=1
        )

        rospy.loginfo(
            "ps2_teleop_i2c started (bus=%d, left=0x%02X, right=0x%02X, max_vel=%d ticks/s)",
            self.i2c_bus, self.addr_left, self.addr_right, self.max_vel
        )

    def status_cb(self, msg):
        self.connected = bool(msg.data)
        if not self.connected:
            self.v_left = 0
            self.v_right = 0
            self.send_stop_both()

    def joy_cb(self, msg):
        self.last_joy_time = rospy.Time.now()
        if len(msg.axes) < 3:
            return

        # Hold Cross (buttons[0]) for immediate emergency stop
        if len(msg.buttons) > 0 and msg.buttons[0] == 1:
            self.estop = True
            self.v_left = 0
            self.v_right = 0
            return
        self.estop = False

        # Left Stick Y (axes[1]): forward (+1) / backward (-1)
        # Right Stick X (axes[2]): turn left/right
        linear = msg.axes[1]
        angular = -msg.axes[2] if self.invert_angular else msg.axes[2]

        left_norm = max(-1.0, min(1.0, linear + angular))
        right_norm = max(-1.0, min(1.0, linear - angular))

        self.v_left = int(round(left_norm * self.max_vel))
        self.v_right = int(round(right_norm * self.max_vel))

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
        try:
            while not rospy.is_shutdown():
                now = rospy.Time.now()
                timed_out = (now - self.last_joy_time).to_sec() > self.joy_timeout_sec
                if not self.connected or self.estop or timed_out:
                    self.send_stop_both()
                else:
                    self.send_vel(self.addr_left, self.v_left)
                    self.send_vel(self.addr_right, self.v_right)
                rate.sleep()
        finally:
            self.send_stop_both()
            self.bus.close()


if __name__ == "__main__":
    rospy.init_node("ps2_teleop_i2c")
    node = PS2TeleopI2C()
    node.spin()

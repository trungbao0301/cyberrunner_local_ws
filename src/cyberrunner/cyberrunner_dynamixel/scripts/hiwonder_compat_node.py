#!/usr/bin/env python3

import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from cyberrunner_interfaces.msg import DynamixelVel
from cyberrunner_interfaces.srv import DynamixelReset

try:
    import hid
except ImportError:
    hid = None


DEFAULT_VID = 0x0483
DEFAULT_PID = 0x5750


def _u16(value):
    value = int(value) & 0xFFFF
    return value & 0xFF, (value >> 8) & 0xFF


def _clamp(value, low, high):
    return max(low, min(high, value))


class HiwonderHID:
    def __init__(self, vid=DEFAULT_VID, pid=DEFAULT_PID):
        self.vid = int(vid)
        self.pid = int(pid)
        self.dev = None
        self._use_65 = None
        self.connect()

    def connect(self):
        if hid is None:
            return False

        try:
            self.dev = hid.Device(vid=self.vid, pid=self.pid)
            self.dev.nonblocking = True
            self._use_65 = None
            return True
        except Exception:
            self.dev = None
            return False

    def close(self):
        try:
            if self.dev:
                self.dev.close()
        except Exception:
            pass
        self.dev = None

    def _write64(self, payload):
        if self.dev is None:
            return False
        if len(payload) > 64:
            raise ValueError("Hiwonder HID payload is longer than 64 bytes")

        packet = payload + bytes(64 - len(payload))

        if self._use_65 is True:
            self.dev.write(bytes([0x00]) + packet)
            return True
        if self._use_65 is False:
            self.dev.write(packet)
            return True

        try:
            self.dev.write(bytes([0x00]) + packet)
            self._use_65 = True
        except Exception:
            self.dev.write(packet)
            self._use_65 = False

        return True

    def move_two(self, servo1_id, pos1, servo2_id, pos2, time_ms=100):
        if self.dev is None:
            return False

        pos1 = _clamp(int(pos1), 0, 1000)
        pos2 = _clamp(int(pos2), 0, 1000)
        time_ms = _clamp(int(time_ms), 0, 30000)

        t_low, t_high = _u16(time_ms)
        p1_low, p1_high = _u16(pos1)
        p2_low, p2_high = _u16(pos2)

        # CMD_SERVO_MOVE: header, len, command, count, time, servo data.
        payload = bytes(
            [
                0x55,
                0x55,
                0x0B,
                0x03,
                0x02,
                t_low,
                t_high,
                int(servo1_id) & 0xFF,
                p1_low,
                p1_high,
                int(servo2_id) & 0xFF,
                p2_low,
                p2_high,
            ]
        )

        try:
            return self._write64(payload)
        except Exception:
            self.close()
            return False


class HiwonderCompatNode(Node):
    def __init__(self):
        super().__init__("cyberrunner_hiwonder_compat")

        self.declare_parameter("vid", DEFAULT_VID)
        self.declare_parameter("pid", DEFAULT_PID)
        self.declare_parameter("servo1_id", 1)
        self.declare_parameter("servo2_id", 2)
        self.declare_parameter("home_pos_1", 500)
        self.declare_parameter("home_pos_2", 500)
        self.declare_parameter("servo_min_1", 350)
        self.declare_parameter("servo_max_1", 650)
        self.declare_parameter("servo_min_2", 350)
        self.declare_parameter("servo_max_2", 650)
        self.declare_parameter("scale_1", 0.5)
        self.declare_parameter("scale_2", 0.5)
        self.declare_parameter("move_time_ms", 100)
        self.declare_parameter("reset_time_ms", 600)
        self.declare_parameter("reconnect_interval", 2.0)

        self.vid = int(self.get_parameter("vid").value)
        self.pid = int(self.get_parameter("pid").value)
        self.servo1_id = int(self.get_parameter("servo1_id").value)
        self.servo2_id = int(self.get_parameter("servo2_id").value)
        self.home_pos_1 = int(self.get_parameter("home_pos_1").value)
        self.home_pos_2 = int(self.get_parameter("home_pos_2").value)
        self.servo_min_1 = int(self.get_parameter("servo_min_1").value)
        self.servo_max_1 = int(self.get_parameter("servo_max_1").value)
        self.servo_min_2 = int(self.get_parameter("servo_min_2").value)
        self.servo_max_2 = int(self.get_parameter("servo_max_2").value)
        self.scale_1 = float(self.get_parameter("scale_1").value)
        self.scale_2 = float(self.get_parameter("scale_2").value)
        self.move_time_ms = int(self.get_parameter("move_time_ms").value)
        self.reset_time_ms = int(self.get_parameter("reset_time_ms").value)
        self.reconnect_interval = float(
            self.get_parameter("reconnect_interval").value
        )

        if hid is None:
            self.get_logger().error(
                "Python module 'hid' is not installed. Install hid/hidapi before "
                "using the Hiwonder compatibility node."
            )

        self.hid = HiwonderHID(self.vid, self.pid)
        if self.hid.dev is not None:
            self.get_logger().info(
                f"Opened Hiwonder HID {self.vid:04x}:{self.pid:04x}"
            )
            time.sleep(0.1)
            self.go_home(self.reset_time_ms)
        else:
            self.get_logger().error(
                "Could not open Hiwonder HID. The node will keep retrying."
            )

        self.subscription = self.create_subscription(
            DynamixelVel,
            "cyberrunner_dynamixel/cmd",
            self.on_cmd,
            1,
        )
        self.service = self.create_service(
            DynamixelReset,
            "cyberrunner_dynamixel/reset",
            self.on_reset,
        )
        self.reconnect_timer = self.create_timer(
            self.reconnect_interval,
            self.check_connection,
        )

    def check_connection(self):
        if self.hid.dev is not None:
            return

        if self.hid.connect():
            self.get_logger().info("Reconnected to Hiwonder HID")
            time.sleep(0.1)
            self.go_home(self.reset_time_ms)
        else:
            self.get_logger().warn("Hiwonder HID reconnect failed")

    def command_to_position(self, vel_1, vel_2):
        pos1 = self.home_pos_1 + float(vel_1) * self.scale_1
        pos2 = self.home_pos_2 + float(vel_2) * self.scale_2

        pos1 = _clamp(round(pos1), self.servo_min_1, self.servo_max_1)
        pos2 = _clamp(round(pos2), self.servo_min_2, self.servo_max_2)
        return int(pos1), int(pos2)

    def go_home(self, time_ms):
        return self.hid.move_two(
            self.servo1_id,
            self.home_pos_1,
            self.servo2_id,
            self.home_pos_2,
            time_ms,
        )

    def on_cmd(self, msg):
        if self.hid.dev is None:
            return

        pos1, pos2 = self.command_to_position(msg.vel_1, msg.vel_2)
        ok = self.hid.move_two(
            self.servo1_id,
            pos1,
            self.servo2_id,
            pos2,
            self.move_time_ms,
        )

        if not ok:
            self.get_logger().warn("Hiwonder command failed; will reconnect")
            self.hid.close()
            return

        self.get_logger().info(
            f"cmd vel=({msg.vel_1:.2f}, {msg.vel_2:.2f}) "
            f"pos=({pos1}, {pos2})",
            throttle_duration_sec=2.0,
        )

    def on_reset(self, request, response):
        ok = self.go_home(self.reset_time_ms)
        response.success = 1 if ok else 0
        if not ok:
            self.hid.close()
        return response


def main(args=None):
    rclpy.init(args=args)
    node = HiwonderCompatNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.hid.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

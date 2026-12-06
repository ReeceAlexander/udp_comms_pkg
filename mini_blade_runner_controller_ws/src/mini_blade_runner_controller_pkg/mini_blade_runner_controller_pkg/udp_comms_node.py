#!/usr/bin/env python3

import math
import socket

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile


class CmdVelBridge(Node):
    FULL_SCALE_RPM = 60.0
    PERIOD_S = 0.05
    UDP_TIMEOUT_S = 0.03
    ZERO = (0.0, 0.0)

    def __init__(self):
        super().__init__("mini_br_cmd_vel_bridge")

        self.declare_parameter("rpm_cap", 60.0)
        self.declare_parameter("ramp_rpm_per_s", 30.0)

        self.cap = float(self.get_parameter("rpm_cap").value)
        self.ramp = float(self.get_parameter("ramp_rpm_per_s").value)
        if not 0.0 < self.cap <= self.FULL_SCALE_RPM:
            raise ValueError("rpm_cap must be greater than 0 and at most 60")
        if not math.isfinite(self.ramp) or self.ramp <= 0.0:
            raise ValueError("ramp_rpm_per_s must be finite and positive")

        self.sock = None
        self.link_ready = False
        self.fault_reported = False
        self.target = self.ZERO
        self.output = self.ZERO

        self.sub = self.create_subscription(
            Twist, "/cmd_vel", self.on_twist, QoSProfile(depth=1)
        )
        self.timer = self.create_timer(self.PERIOD_S, self.send_drive)
        self.get_logger().info(
            f"Sending neutral at startup. Output cap: {self.cap:.2f} RPM"
        )

    def open_socket(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind(("192.168.10.1", 0))
            sock.connect(("192.168.10.2", 5000))
            sock.settimeout(self.UDP_TIMEOUT_S)
        except OSError:
            sock.close()
            raise
        return sock

    def close_socket(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None

    def on_twist(self, msg):
        if not self.link_ready:
            return

        forward = msg.linear.x
        turn = msg.angular.z
        if not math.isfinite(forward) or not math.isfinite(turn):
            self.target = self.ZERO
            self.output = self.ZERO
            self.get_logger().warning("Invalid Twist; commanding zero RPM")
            return

        forward = max(-1.0, min(1.0, forward))
        turn = max(-1.0, min(1.0, turn))

        left = self.FULL_SCALE_RPM * (forward - turn)
        right = self.FULL_SCALE_RPM * (forward + turn)
        scale = max(1.0, max(abs(left), abs(right)) / self.cap)

        # Raw motor signs: left positive, right negative for forward.
        self.target = (left / scale, -right / scale)

    def send_drive(self):
        # Advance both outputs together while limiting their change per tick.
        delta = tuple(t - o for t, o in zip(self.target, self.output))
        step = self.ramp * self.PERIOD_S
        scale = max(1.0, max(abs(d) for d in delta) / step)
        self.output = tuple(o + d / scale for o, d in zip(self.output, delta))

        left, right = self.output
        packet = f"V1,DRIVE,0,{left:.2f},{right:.2f}".encode("ascii")

        try:
            if self.sock is None:
                self.sock = self.open_socket()

            self.sock.send(packet)
            reply = self.sock.recv(128)
            if reply != b"ACK:DRIVE:QUEUED":
                raise RuntimeError(f"unexpected reply: {reply!r}")

        except (OSError, RuntimeError) as exc:
            self.link_ready = False
            self.target = self.ZERO
            self.output = self.ZERO
            # A new socket keeps a late ACK from the failed exchange
            # from being mistaken for the ACK to the next zero command.
            self.close_socket()

            if not self.fault_reported:
                self.get_logger().warning(
                    f"UDP exchange failed: {exc}; next command will be zero"
                )
                self.fault_reported = True
            return

        if not self.link_ready:
            self.link_ready = True
            self.fault_reported = False
            self.get_logger().info("Zero command acknowledged; ready for /cmd_vel")

    def stop(self):
        self.timer.cancel()
        try:
            if self.sock is not None:
                self.sock.send(b"V1,DRIVE,0,0.00,0.00")
        except OSError:
            pass
        finally:
            self.close_socket()


def main():
    rclpy.init()
    node = None
    try:
        node = CmdVelBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
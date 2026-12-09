#!/usr/bin/env python3
from collections import deque
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class WheelSlipGate(Node):
    def __init__(self):
        super().__init__('wheel_slip_gate')

        self.declare_parameter('impact_window_sec', 0.15)
        self.declare_parameter('flat_imu_window_sec', 0.35)
        self.declare_parameter('impact_decel_thresh', 15.0)
        self.declare_parameter('max_valid_vx', 2.8)
        self.declare_parameter('flat_stall_min_vx', 1.2)
        self.declare_parameter('flat_stall_max_abs_ax', 0.5)
        self.declare_parameter('stall_max_imu_ax_mean', 1.2)
        self.declare_parameter('release_vx_thresh', 0.15)
        self.declare_parameter('release_imu_ax_thresh', 1.2)

        self.impact_window_sec = float(self.get_parameter('impact_window_sec').value)
        self.flat_imu_window_sec = float(self.get_parameter('flat_imu_window_sec').value)
        self.impact_decel_thresh = float(self.get_parameter('impact_decel_thresh').value)
        self.max_valid_vx = float(self.get_parameter('max_valid_vx').value)
        self.flat_stall_min_vx = float(self.get_parameter('flat_stall_min_vx').value)
        self.flat_stall_max_abs_ax = float(self.get_parameter('flat_stall_max_abs_ax').value)
        self.stall_max_imu_ax_mean = float(self.get_parameter('stall_max_imu_ax_mean').value)
        self.release_vx_thresh = float(self.get_parameter('release_vx_thresh').value)
        self.release_imu_ax_thresh = float(self.get_parameter('release_imu_ax_thresh').value)

        self.imu_buf = deque()   # (t_sec, ax)
        self.vx_buf = deque()    # (t_sec, vx)
        self.last_t = None

        self.stall_latched = False
        self.stall_sign = 0.0

        self.imu_sub = self.create_subscription(
            Imu, '/imu/data_calibrated', self.imu_cb, 50
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/wheelENC/data', self.odom_cb, 50
        )
        self.odom_pub = self.create_publisher(
            Odometry, '/wheelENC/filtered', 50
        )

        self.get_logger().info('Wheel slip-gate active: /wheelENC/data -> /wheelENC/filtered')

    def _msg_time_sec(self, stamp) -> float:
        t_ns = Time.from_msg(stamp).nanoseconds
        if t_ns == 0:
            t_ns = self.get_clock().now().nanoseconds
        return t_ns * 1e-9

    def _reset_on_time_jump(self, now: float):
        if self.last_t is not None and now < self.last_t - 0.5:
            self.imu_buf.clear()
            self.vx_buf.clear()
            self.stall_latched = False
            self.stall_sign = 0.0
            self.get_logger().info('Clock reset detected; cleared slip-gate state.')
        self.last_t = now

    def imu_cb(self, msg: Imu):
        t = self._msg_time_sec(msg.header.stamp)
        self._reset_on_time_jump(t)
        self.imu_buf.append((t, msg.linear_acceleration.x))
        cutoff = t - self.flat_imu_window_sec
        while self.imu_buf and self.imu_buf[0][0] < cutoff:
            self.imu_buf.popleft()

    def odom_cb(self, msg: Odometry):
        t = self._msg_time_sec(msg.header.stamp)
        self._reset_on_time_jump(t)

        vx = msg.twist.twist.linear.x
        abs_vx = abs(vx)
        sign_vx = 1.0 if vx > 0.0 else (-1.0 if vx < 0.0 else 0.0)

        self.vx_buf.append((t, vx))
        vx_cutoff = t - self.flat_imu_window_sec
        while len(self.vx_buf) > 2 and self.vx_buf[0][0] < vx_cutoff:
            self.vx_buf.popleft()

        imu_cutoff = t - self.flat_imu_window_sec
        while self.imu_buf and self.imu_buf[0][0] < imu_cutoff:
            self.imu_buf.popleft()

        # Pass through cleanly while imu_bias_calibrator is in its ~2s startup window
        if not self.imu_buf:
            self.odom_pub.publish(msg)
            return

        recent_ax = [a for ts, a in self.imu_buf if ts >= t - self.impact_window_sec]
        if not recent_ax:
            recent_ax = [self.imu_buf[-1][1]]

        ax_recent_mean = sum(recent_ax) / len(recent_ax)
        ax_along_vx = sign_vx * ax_recent_mean
        max_opp_decel = max((-sign_vx * a for a in recent_ax), default=0.0) if sign_vx != 0.0 else 0.0

        imu_span = self.imu_buf[-1][0] - self.imu_buf[0][0]
        vx_span = self.vx_buf[-1][0] - self.vx_buf[0][0]
        max_abs_ax_window = max(abs(a) for _, a in self.imu_buf)
        min_abs_vx_window = min(abs(v) for _, v in self.vx_buf)

        if self.stall_latched:
            stopped = abs_vx <= self.release_vx_thresh
            reversed_with_traction = (
                sign_vx != 0.0
                and sign_vx != self.stall_sign
                and abs_vx > self.release_vx_thresh
                and ax_along_vx >= self.release_imu_ax_thresh
            )
            if stopped or reversed_with_traction:
                self.stall_latched = False
                self.stall_sign = 0.0
                self.get_logger().info(f'Slip-gate RELEASED (vx={vx:+.2f} m/s)')
        else:
            impact_trigger = (
                abs_vx >= 0.4
                and max_opp_decel >= self.impact_decel_thresh
            )
            overspeed_stall = (
                abs_vx > self.max_valid_vx
                and ax_along_vx <= self.stall_max_imu_ax_mean
            )
            sustained_flat_imu_stall = (
                imu_span >= 0.25
                and vx_span >= 0.25
                and min_abs_vx_window >= self.flat_stall_min_vx
                and max_abs_ax_window <= self.flat_stall_max_abs_ax
            )

            if impact_trigger or overspeed_stall or sustained_flat_imu_stall:
                self.stall_latched = True
                self.stall_sign = sign_vx
                reason = (
                    f'impact ({max_opp_decel:.1f} m/s^2)' if impact_trigger
                    else f'overspeed stall (vx={vx:+.2f}, ax_mean={ax_recent_mean:+.2f})' if overspeed_stall
                    else f'flat IMU stall (min_vx={min_abs_vx_window:.2f}, max_ax={max_abs_ax_window:.2f})'
                )
                self.get_logger().warn(f'Slip-gate LATCHED -> vx=0.0 [{reason}]')

        if self.stall_latched:
            msg.twist.twist.linear.x = 0.0
        elif abs_vx > self.max_valid_vx:
            # Brief launch wheelspin with real chassis acceleration: clamp without latching
            msg.twist.twist.linear.x = math.copysign(self.max_valid_vx, vx)

        self.odom_pub.publish(msg)


def main():
    rclpy.init()
    node = WheelSlipGate()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
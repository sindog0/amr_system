#!/usr/bin/env python3
"""Publish a simulated battery state from elapsed time and wheel motion."""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState


class SimBattery(Node):

    def __init__(self):
        super().__init__('sim_battery')
        self.capacity = self.declare_parameter('capacity_ah', 20.0).value
        initial = self.declare_parameter('initial_percentage', 1.0).value
        self.voltage = self.declare_parameter('nominal_voltage', 24.0).value
        self.idle_current = self.declare_parameter('idle_current_a', 0.6).value
        self.drive_current = self.declare_parameter('drive_current_a', 3.0).value
        if not (math.isfinite(self.capacity) and math.isfinite(self.voltage)
                and self.capacity > 0 and self.voltage > 0 and 0 <= initial <= 1
                and 0 <= self.idle_current <= self.drive_current < math.inf):
            raise ValueError('Invalid simulated battery parameters')

        self.charge = self.capacity * initial
        self.last_update = None
        self.last_odom = None
        self.moving = False
        self.publisher = self.create_publisher(
            BatteryState, '/battery_state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/diff_drive_controller/odom', self.on_odom, 10,
        )
        self.timer = self.create_timer(1.0, self.publish_state)

    def on_odom(self, message):
        twist = message.twist.twist
        self.moving = abs(twist.linear.x) > 0.01 or abs(twist.angular.z) > 0.02
        self.last_odom = self.get_clock().now()

    def publish_state(self):
        now = self.get_clock().now()
        moving = self.moving and self.last_odom is not None and (
            0 <= (now - self.last_odom).nanoseconds <= 1_000_000_000
        )
        load = self.drive_current if moving else self.idle_current
        if self.last_update is not None:
            elapsed = max(0.0, (now - self.last_update).nanoseconds / 1e9)
            self.charge = max(0.0, self.charge - load * elapsed / 3600.0)
        self.last_update = now

        state = BatteryState()
        state.header.stamp = now.to_msg()
        state.voltage = self.voltage
        state.temperature = math.nan
        state.capacity = state.design_capacity = self.capacity
        state.charge = self.charge
        state.percentage = self.charge / self.capacity
        state.present = True
        state.current = -load if self.charge > 0 else 0.0
        state.power_supply_status = (
            BatteryState.POWER_SUPPLY_STATUS_DISCHARGING if state.current < 0
            else BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING
        )
        self.publisher.publish(state)


def main():
    rclpy.init()
    node = None
    try:
        node = SimBattery()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

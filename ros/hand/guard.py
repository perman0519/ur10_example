#!/usr/bin/env python3
"""Separate Jetson watchdog. Never activates or automatically resets a controller."""
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Int64, String
from std_srvs.srv import Trigger


CONTROLLER = "scaled_joint_trajectory_controller"


class Guard(Node):
    def __init__(self, mock):
        super().__init__("hand_guard")
        self.mock = mock
        self.matched = False
        self.tripped = False
        self.active_at = None
        self.controller_active_at = 0
        self.pending = None
        self.confirmed = False
        self.last_switch = 0
        self.permit = self.create_publisher(Int64, "/hand/permit", 1)
        self.switch = self.create_client(SwitchController, "/controller_manager/switch_controller")
        self.listing = self.create_client(ListControllers, "/controller_manager/list_controllers")
        self.stop = self.create_client(Trigger, "/hand/stop")
        self.create_subscription(String, "/robot_description", self.description,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Int64, "/hand/heartbeat", self.heartbeat, 1)
        self.create_service(Trigger, "/hand/trip", self.trip_service)
        self.create_timer(0.02, self.check)
        self.create_timer(0.1, self.inspect_controller)

    def inspect_controller(self):
        if self.pending or not self.listing.service_is_ready():
            return
        self.request_at = time.monotonic_ns()
        self.pending = self.listing.call_async(ListControllers.Request())
        self.pending.add_done_callback(self.controller_state)

    def controller_state(self, result):
        self.pending = None
        self.controller_active_at = 0
        if result.exception():
            return
        for c in result.result().controller:
            if c.name != CONTROLLER:
                continue
            if c.state == "active":
                self.controller_active_at = self.request_at
                if self.tripped and self.request_at - self.last_switch > 1_500_000_000:
                    self.confirmed = False
                    self.deactivate()
            if self.tripped and c.state == "inactive" and not self.confirmed:
                self.confirmed = True
                self.get_logger().info("Verified trajectory controller inactive")

    def description(self, msg):
        fake = "mock_components/GenericSystem" in msg.data
        real = "ur_robot_driver/URPositionHardwareInterface" in msg.data
        self.matched = (fake and not real) if self.mock else (real and not fake)

    def heartbeat(self, msg):
        now = time.monotonic_ns()
        if 0 <= now - abs(msg.data) < 150_000_000:
            self.active_at = msg.data if msg.data > 0 else None

    def check(self):
        now = time.monotonic_ns()
        if self.active_at and now - self.active_at >= 200_000_000:
            self.trip("active hand bridge heartbeat lost")
        ready = (self.matched and not self.tripped and self.switch.service_is_ready()
                 and now - self.controller_active_at < 350_000_000)
        self.permit.publish(Int64(data=now if ready else -now))

    def trip_service(self, _request, response):
        self.trip("independent stop requested")
        response.success = self.tripped
        response.message = "guard latched; verify controller inactive and check RG2 separately"
        return response

    def trip(self, why):
        if self.tripped:
            return
        self.tripped = True
        self.get_logger().error(why)
        self.permit.publish(Int64(data=-time.monotonic_ns()))
        if self.stop.service_is_ready():
            self.stop.call_async(Trigger.Request())
        self.deactivate()

    def deactivate(self):
        self.last_switch = time.monotonic_ns()
        if not self.matched or not self.switch.service_is_ready():
            self.get_logger().error("Cannot verify driver or reach controller manager. Check hardware E-stop.")
            return
        req = SwitchController.Request()
        req.deactivate_controllers = [CONTROLLER]
        req.strictness = SwitchController.Request.STRICT
        req.timeout.sec = 1
        self.switch.call_async(req).add_done_callback(self.confirm)

    def confirm(self, result):
        if result.exception() or not result.result().ok:
            self.get_logger().error("Deactivation unconfirmed. Check hardware E-stop.")
        else:
            self.get_logger().info("Controller manager accepted deactivation")


if __name__ == "__main__":
    if sys.argv[1:] not in (["--real"], ["--mock"], ["--docker-mock"]):
        sys.exit("choose --mock or --real")
    rclpy.init()
    guard = Guard(sys.argv[1] != "--real")
    try:
        rclpy.spin(guard)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        guard.destroy_node()
        rclpy.try_shutdown()

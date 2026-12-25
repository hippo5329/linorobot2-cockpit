#!/usr/bin/env python3
# ==============================================================================
# twist_to_stamped.py — plain Twist on cmd_vel_unstamped -> TwistStamped on cmd_vel
#
# The firmware subscribes ONLY to geometry_msgs/TwistStamped on `cmd_vel`
# (firmware/src/main.cpp). Nav2 already publishes that type, but the plain
# `Twist` publishers -- teleop_twist_keyboard, `ros2 topic pub`, gamepad
# tools -- do not. This host-side bridge stamps them, so they keep working
# without the firmware carrying a second XRCE subscription.
#
# Relative topic names on purpose: under a namespace the node bridges
# `<ns>/cmd_vel_unstamped` -> `<ns>/cmd_vel` with no remapping.
#
# QoS: the subscription is BEST_EFFORT so it matches both RELIABLE
# publishers (teleop_twist_keyboard, `ros2 topic pub`) and BEST_EFFORT
# ones; the publisher is RELIABLE so it matches both the firmware's
# BEST_EFFORT subscriber and RELIABLE ROS 2 subscribers.
# ==============================================================================
import sys

# The ROS 2 stack is imported but NOT required to import this module, so
# the conversion below stays testable in the hermetic suite (see
# tests/test_twist_to_stamped.py). The failure is reported in main().
ROS_IMPORT_ERROR = None
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from geometry_msgs.msg import Twist, TwistStamped
except ImportError as exc:                                  # pragma: no cover
    ROS_IMPORT_ERROR = exc
    Node = object


def convert_twist(msg, stamp, frame_id, twist_stamped_cls=None):
    """Stamp a plain Twist as a TwistStamped, copying the twist field by field.

    `stamp` is a builtin_interfaces/Time message (the caller passes
    `node.get_clock().now().to_msg()`). `twist_stamped_cls` is injectable
    so the conversion can be unit-tested without a ROS environment.
    """
    cls = twist_stamped_cls or TwistStamped
    out = cls()
    out.header.stamp = stamp
    out.header.frame_id = frame_id
    out.twist.linear.x = msg.linear.x
    out.twist.linear.y = msg.linear.y
    out.twist.linear.z = msg.linear.z
    out.twist.angular.x = msg.angular.x
    out.twist.angular.y = msg.angular.y
    out.twist.angular.z = msg.angular.z
    return out


class TwistToStampedNode(Node):
    def __init__(self):
        super().__init__("twist_to_stamped")
        self.declare_parameter("frame_id", "base_footprint")
        self.frame_id = str(self.get_parameter("frame_id").value)
        sub_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=10)
        pub_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, depth=10)
        self.create_subscription(Twist, "cmd_vel_unstamped", self._on_twist, sub_qos)
        self._pub = self.create_publisher(TwistStamped, "cmd_vel", pub_qos)

    def _on_twist(self, msg):
        stamped = convert_twist(msg, self.get_clock().now().to_msg(), self.frame_id)
        self._pub.publish(stamped)


def main():
    if ROS_IMPORT_ERROR is not None:
        print(f"Error: cannot import the ROS 2 Python stack: {ROS_IMPORT_ERROR}",
              file=sys.stderr)
        print(f"  interpreter: {sys.executable}", file=sys.stderr)
        return 1
    rclpy.init()
    node = TwistToStampedNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main() or 0)

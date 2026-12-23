#!/usr/bin/env python3
"""Publish a smoothed view_focus frame near the arm's tool so the RViz camera follows it."""

import math

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
import tf2_ros
from waybionic_teleop.ros_shutdown import is_shutdown_error


class CameraFollower(Node):
    """Track a point between the shoulder and the tool, low-pass filtered so the view glides."""

    def __init__(self, **kwargs):
        super().__init__('camera_follower', **kwargs)
        self.fixed_frame = self.declare_parameter('fixed_frame', 'base_link').value
        self.tool_frame = self.declare_parameter('tool_frame', 'tool_link').value
        self.anchor_frame = self.declare_parameter('anchor_frame', 'shoulder_link').value
        self.focus_frame = self.declare_parameter('focus_frame', 'view_focus').value
        self.tool_weight = self.declare_parameter('tool_weight', 0.7).value
        self.smoothing = self.declare_parameter('smoothing_s', 0.25).value
        self.follow = self.declare_parameter('follow', True).value
        # Used until the arm's TF exists, and as the fixed view when follow is false.
        self.focus = tuple(self.declare_parameter('default_focus', [0.0, 0.0, 0.35]).value)
        rate = self.declare_parameter('rate_hz', 60.0).value
        if not (math.isfinite(rate) and rate > 0.0):
            raise ValueError(f'rate_hz must be positive, not {rate}')
        if not (math.isfinite(self.smoothing) and self.smoothing >= 0.0):
            raise ValueError(f'smoothing_s must be zero or more, not {self.smoothing}')
        if not math.isfinite(self.tool_weight):
            raise ValueError(f'tool_weight must be finite, not {self.tool_weight}')
        if len(self.focus) != 3 or not all(map(math.isfinite, self.focus)):
            raise ValueError(f'default_focus must be three finite numbers, not {self.focus}')
        self.period = 1.0 / rate
        # Zero smoothing means the view jumps straight to the tool.
        self.blend = (1.0 - math.exp(-self.period / self.smoothing)
                      if self.smoothing > 0.0 else 1.0)
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.broadcaster = tf2_ros.TransformBroadcaster(self)
        self.create_timer(self.period, self.update)

    def position(self, frame):
        transform = self.buffer.lookup_transform(self.fixed_frame, frame, Time())
        offset = transform.transform.translation
        return offset.x, offset.y, offset.z

    def update(self):
        goal = self.focus
        if self.follow:
            try:
                tool, anchor = self.position(self.tool_frame), self.position(self.anchor_frame)
            except tf2_ros.TransformException:
                pass
            else:
                goal = [self.tool_weight * t + (1.0 - self.tool_weight) * a
                        for t, a in zip(tool, anchor)]
        self.focus = tuple(f + self.blend * (g - f) for f, g in zip(self.focus, goal))
        message = TransformStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.fixed_frame
        message.child_frame_id = self.focus_frame
        offset = message.transform.translation
        offset.x, offset.y, offset.z = self.focus
        message.transform.rotation.w = 1.0
        self.broadcaster.sendTransform(message)


def main():
    rclpy.init()
    node = CameraFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (RuntimeError, TypeError) as error:
        if not is_shutdown_error(error):
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

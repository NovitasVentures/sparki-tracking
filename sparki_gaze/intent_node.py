import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3, Twist


class IntentNode(Node):
    """
    Converts iris gaze into drive intent.

    Iris x drives turning: look left = turn left, look right = turn right.
    A dwell gate requires the gaze to hold outside the deadzone for
    dwell_ms before committing a turn. Within the deadzone, drives straight.

    If no iris message arrives within stale_ms, stops (face lost).
    iris_node already suppresses low-confidence detections upstream,
    so no separate confidence gate is needed here.
    """

    def __init__(self):
        super().__init__('intent_node')
        self.declare_parameter('yaw_deadzone',  0.12)
        self.declare_parameter('dwell_ms',      300)
        self.declare_parameter('stale_ms',      500)
        self.declare_parameter('linear_speed',  0.3)
        self.declare_parameter('angular_scale', 1.2)

        self._yaw_dz    = self.get_parameter('yaw_deadzone').value
        self._dwell_ms  = self.get_parameter('dwell_ms').value
        self._stale_ms  = self.get_parameter('stale_ms').value
        self._lin_speed = self.get_parameter('linear_speed').value
        self._ang_scale = self.get_parameter('angular_scale').value

        self._dwell_start    = None
        self._current_offset = 0.0
        self._last_iris_time = None

        self._pub = self.create_publisher(Twist, '/intent/drive', 1)
        self.create_subscription(Vector3, '/gaze/iris', self._on_iris, 1)

        rate = 1000.0 / self._stale_ms
        self.create_timer(1.0 / rate, self._check_stale)

    def _check_stale(self):
        if self._last_iris_time is None:
            self._pub.publish(Twist())
            return
        elapsed = (self.get_clock().now() - self._last_iris_time).nanoseconds * 1e-6
        if elapsed > self._stale_ms:
            self._dwell_start = None
            self._pub.publish(Twist())

    def _on_iris(self, msg):
        self._last_iris_time = self.get_clock().now()
        offset = msg.x - 0.5   # positive = gaze right

        if abs(offset) < self._yaw_dz:
            self._dwell_start = None
            self._publish_forward()
            return

        now = self.get_clock().now()

        # Reset dwell if direction flipped
        if self._dwell_start is None or (
            (offset > 0) != (self._current_offset > 0)
        ):
            self._dwell_start    = now
            self._current_offset = offset
            self._publish_forward()
            return

        self._current_offset = offset
        elapsed_ms = (now - self._dwell_start).nanoseconds * 1e-6
        if elapsed_ms < self._dwell_ms:
            self._publish_forward()
            return

        # Dwell satisfied — mix in angular
        sign   = 1.0 if offset > 0 else -1.0
        scaled = (abs(offset) - self._yaw_dz) / (0.5 - self._yaw_dz)
        # Gaze right → angular.z negative (turn right, ROS convention)
        angular_z = -sign * scaled * self._ang_scale

        twist = Twist()
        twist.linear.x  = self._lin_speed
        twist.angular.z = angular_z
        self._pub.publish(twist)

    def _publish_forward(self):
        twist = Twist()
        twist.linear.x = self._lin_speed
        self._pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = IntentNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

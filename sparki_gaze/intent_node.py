import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3, Twist


class IntentNode(Node):
    """
    Converts nose-tip gaze into drive intent.

    Uses an exponential moving average of recent nose x positions to
    estimate the user's personal center (accounts for camera offset and
    individual face geometry). Turns are triggered when the nose deviates
    beyond yaw_deadzone from that learned center.
    """

    def __init__(self):
        super().__init__('intent_node')
        self.declare_parameter('yaw_deadzone',  0.10)
        self.declare_parameter('dwell_ms',      200)
        self.declare_parameter('stale_ms',      2000)
        self.declare_parameter('linear_speed',  0.3)
        self.declare_parameter('angular_scale', 1.5)
        self.declare_parameter('center_alpha',  0.02)  # EMA smoothing for center

        self._yaw_dz    = self.get_parameter('yaw_deadzone').value
        self._dwell_ms  = self.get_parameter('dwell_ms').value
        self._stale_ms  = self.get_parameter('stale_ms').value
        self._lin_speed = self.get_parameter('linear_speed').value
        self._ang_scale = self.get_parameter('angular_scale').value
        self._alpha     = self.get_parameter('center_alpha').value

        self._center         = None   # learned nose center, initialized on first msg
        self._dwell_start    = None
        self._current_offset = 0.0
        self._last_iris_time = None

        self._pub = self.create_publisher(Twist, '/intent/drive', 1)
        self.create_subscription(Vector3, '/gaze/iris', self._on_iris, 10)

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

        # Initialize or update learned center using EMA —
        # only update center when near center to avoid turning contaminating it
        if self._center is None:
            self._center = msg.x
        else:
            offset_from_current = msg.x - self._center
            if abs(offset_from_current) < self._yaw_dz * 2:
                self._center += self._alpha * offset_from_current

        offset = msg.x - self._center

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

        # Dwell satisfied — commit turn
        sign   = 1.0 if offset > 0 else -1.0
        scaled = min(1.0, (abs(offset) - self._yaw_dz) / (0.4 - self._yaw_dz))
        # Nose right = gaze right = robot turns right = angular.z negative (ROS)
        angular_z = -sign * scaled * self._ang_scale

        twist = Twist()
        twist.linear.x  = self._lin_speed
        twist.angular.z = angular_z
        self._pub.publish(twist)
        self.get_logger().debug(
            f'center={self._center:.3f} offset={offset:+.3f} ang={angular_z:+.2f}'
        )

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

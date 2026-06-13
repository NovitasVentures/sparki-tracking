import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3, Twist
from std_msgs.msg import Float32


class IntentNode(Node):
    """
    Converts iris gaze into drive intent.

    Iris x drives turning: look left = turn left, look right = turn right.
    A dwell gate requires the gaze to hold outside the deadzone for
    dwell_ms before committing any motion, preventing twitchy commands.
    Confidence below min_confidence suppresses all output.
    """

    def __init__(self):
        super().__init__('intent_node')
        self.declare_parameter('yaw_deadzone', 0.12)   # iris offset from 0.5
        self.declare_parameter('dwell_ms', 300)
        self.declare_parameter('min_confidence', 0.5)
        self.declare_parameter('linear_speed', 0.3)    # m/s nominal
        self.declare_parameter('angular_scale', 1.2)   # rad/s per unit offset

        self._yaw_dz    = self.get_parameter('yaw_deadzone').value
        self._dwell_ms  = self.get_parameter('dwell_ms').value
        self._min_conf  = self.get_parameter('min_confidence').value
        self._lin_speed = self.get_parameter('linear_speed').value
        self._ang_scale = self.get_parameter('angular_scale').value

        self._confidence   = 0.0
        self._dwell_start  = None   # clock time when current intent began
        self._current_offset = 0.0

        self._pub = self.create_publisher(Twist, '/intent/drive', 1)
        self.create_subscription(Vector3, '/gaze/iris',       self._on_iris, 1)
        self.create_subscription(Float32, '/gaze/confidence', self._on_conf, 1)

    def _on_conf(self, msg):
        self._confidence = msg.data

    def _on_iris(self, msg):
        if self._confidence < self._min_conf:
            self._dwell_start = None
            self._publish_stop()
            return

        offset = msg.x - 0.5   # [-0.5, 0.5], positive = gaze right

        if abs(offset) < self._yaw_dz:
            # Inside deadzone — go straight, no dwell needed
            self._dwell_start = None
            self._publish_forward()
            return

        now = self.get_clock().now()

        # New direction or first sample outside deadzone
        if self._dwell_start is None or (
            (offset > 0) != (self._current_offset > 0)
        ):
            self._dwell_start    = now
            self._current_offset = offset
            self._publish_stop()
            return

        self._current_offset = offset

        elapsed_ms = (now - self._dwell_start).nanoseconds * 1e-6
        if elapsed_ms < self._dwell_ms:
            self._publish_stop()
            return

        # Dwell satisfied — commit turn
        # Scale offset [dz, 0.5] → [0, 1] then apply angular_scale
        sign   = 1.0 if offset > 0 else -1.0
        scaled = (abs(offset) - self._yaw_dz) / (0.5 - self._yaw_dz)
        # Positive iris offset = gaze right = robot turns left (ROS convention)
        angular_z = -sign * scaled * self._ang_scale

        twist = Twist()
        twist.linear.x  = self._lin_speed
        twist.angular.z = angular_z
        self._pub.publish(twist)

    def _publish_forward(self):
        twist = Twist()
        twist.linear.x = self._lin_speed
        self._pub.publish(twist)

    def _publish_stop(self):
        self._pub.publish(Twist())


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

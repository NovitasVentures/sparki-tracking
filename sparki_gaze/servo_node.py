import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3
from std_msgs.msg import Float32, Int16


class ServoNode(Node):
    def __init__(self):
        super().__init__('servo_node')
        self.declare_parameter('center_deadband', 0.1)
        self.declare_parameter('max_angle', 90)
        self.declare_parameter('max_slew_rate', 90.0)

        self._deadband = self.get_parameter('center_deadband').value
        self._max_angle = self.get_parameter('max_angle').value
        self._max_slew = self.get_parameter('max_slew_rate').value

        self._confidence = 1.0
        self._current_angle = 0.0
        self._last_time = None

        self._pub = self.create_publisher(Int16, '/sparki/head_cmd', 1)
        self.create_subscription(Vector3, '/gaze/iris', self._on_iris, 1)
        self.create_subscription(Float32, '/gaze/confidence', self._on_conf, 1)

    def _on_conf(self, msg):
        self._confidence = msg.data

    def _on_iris(self, msg):
        now = self.get_clock().now()
        dt = 0.033
        if self._last_time is not None:
            dt = (now - self._last_time).nanoseconds * 1e-9
        self._last_time = now

        # Map iris.x [0,1] to offset from center [-0.5, 0.5]
        offset = msg.x - 0.5

        # Apply center deadband
        half_db = self._deadband / 2.0
        if abs(offset) < half_db:
            target_angle = 0.0
        else:
            # Remove deadband and rescale to [-0.5, 0.5] range beyond it
            sign = math.copysign(1.0, offset)
            scaled = (abs(offset) - half_db) / (0.5 - half_db)
            # Exponential curve: more aggressive at edges
            target_angle = sign * (scaled ** 2) * self._max_angle

        # Confidence modulates slew rate — low confidence slows response
        effective_slew = self._max_slew * max(0.0, self._confidence)
        max_delta = effective_slew * dt
        delta = target_angle - self._current_angle
        delta = max(-max_delta, min(max_delta, delta))
        self._current_angle += delta

        angle = int(round(self._current_angle))
        angle = max(-self._max_angle, min(self._max_angle, angle))

        out = Int16()
        out.data = angle
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ServoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

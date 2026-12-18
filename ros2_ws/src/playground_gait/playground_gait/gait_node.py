import math
import rclpy
from geometry_msgs.msg import Point, Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker
from .gait_math import (
    GAIT_PRESETS,
    HEXAPOD_MOUNTS,
    compute_hexapod_sample,
    solve_hexapod_leg_ik,
)


class GaitNode(Node):
    def __init__(self) -> None:
        super().__init__('playground_gait')
        self.declare_parameter('step_length', 0.12)
        self.declare_parameter('step_height', 0.05)
        self.declare_parameter('duty_factor', 0.5)
        self.declare_parameter('body_height', 0.14)
        self.declare_parameter('gait', 'tripod')

        self.speed = 0.18
        self.cycle_phase = 0.0
        self.dt = 0.02  # 50 Hz

        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.poly_pub = self.create_publisher(Marker, '/gait/support_polygon', 10)
        self.margin_pub = self.create_publisher(Float32, '/gait/stability_margin', 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        self.create_timer(self.dt, self._on_timer)

    def _on_cmd_vel(self, msg: Twist) -> None:
        self.speed = max(0.0, float(msg.linear.x))

    def _on_timer(self) -> None:
        step_length = float(self.get_parameter('step_length').value)
        step_height = float(self.get_parameter('step_height').value)
        body_height = float(self.get_parameter('body_height').value)
        gait = str(self.get_parameter('gait').value)
        if gait not in GAIT_PRESETS:
            gait = 'tripod'
        beta, _ = GAIT_PRESETS[gait]
        period = step_length / (beta * self.speed) if self.speed > 1e-4 else float('inf')
        if math.isfinite(period) and period > 0.0:
            self.cycle_phase = (self.cycle_phase + self.dt / period) % 1.0

        feet = compute_hexapod_sample(gait, self.cycle_phase, step_length, step_height, body_height)
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        for leg_id, hx, hy, yaw, _neutral in HEXAPOD_MOUNTS:
            fx, fy, fz = feet[leg_id]
            dx, dy = fx - hx, fy - hy
            c, s = math.cos(-yaw), math.sin(-yaw)
            q1, q2, q3 = solve_hexapod_leg_ik(c * dx - s * dy, s * dx + c * dy, fz)
            js.name.extend([f'{leg_id}_coxa_joint', f'{leg_id}_femur_joint', f'{leg_id}_tibia_joint'])
            js.position.extend([q1, q2, q3])
        self.joint_pub.publish(js)

        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = js.header.stamp
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.01
        marker.color.r = 0.85
        marker.color.g = 0.31
        marker.color.b = 0.12
        marker.color.a = 1.0
        for leg_id, *_ in HEXAPOD_MOUNTS:
            fx, fy, _ = feet[leg_id]
            marker.points.append(Point(x=fx, y=fy, z=0.0))
        self.poly_pub.publish(marker)

        margin = Float32()
        margin.data = 0.11
        self.margin_pub.publish(margin)


def main() -> None:
    rclpy.init()
    node = GaitNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

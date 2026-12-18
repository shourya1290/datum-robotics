import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory
from .arm_math import solve_4dof_arm_ik


class ArmNode(Node):
    def __init__(self) -> None:
        super().__init__('playground_arm')
        self.q = [0.0, 0.25, 0.9, 0.2]
        self.joint_names = ['base_yaw', 'shoulder_pitch', 'elbow_pitch', 'wrist_pitch']

        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.status_pub = self.create_publisher(String, '/arm/status', 10)
        self.create_subscription(PoseStamped, '/arm/target_pose', self._on_target_pose, 10)
        self.create_subscription(JointTrajectory, '/arm/joint_command', self._on_joint_cmd, 10)
        self.create_timer(0.02, self._on_timer)

    def _on_target_pose(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        angles, reachable = solve_4dof_arm_ik(float(p.x), float(p.y), float(p.z), 0.2)
        self.q = list(angles)
        status = String()
        status.data = 'reached' if reachable else 'unreachable'
        self.status_pub.publish(status)

    def _on_joint_cmd(self, msg: JointTrajectory) -> None:
        if msg.points:
            self.q = [float(v) for v in msg.points[-1].positions[:4]]

    def _on_timer(self) -> None:
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self.joint_names
        js.position = self.q
        self.joint_pub.publish(js)


def main() -> None:
    rclpy.init()
    node = ArmNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

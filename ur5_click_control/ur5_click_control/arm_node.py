"""Node osoby B: komendy /control_command -> JointTrajectory dla UR5."""
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = [
    'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
    'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint',
]


class ArmNode(Node):
    def __init__(self):
        super().__init__('arm_node')
        self.declare_parameter('joint', 'shoulder_lift_joint')
        self.declare_parameter('step', 0.1)          # rad na jedna komende
        self.declare_parameter('move_time', 2.0)     # s (time_from_start)
        self.declare_parameter('max_offset', 0.8)    # rad od pozycji startowej
        self.declare_parameter('min_interval', 0.5)  # s miedzy trajektoriami
        self.declare_parameter('test_on_start', False)
        self.declare_parameter(
            'topic',
            '/scaled_joint_trajectory_controller/joint_trajectory')

        self.joint = self.get_parameter('joint').value
        self.step = self.get_parameter('step').value
        self.move_time = self.get_parameter('move_time').value
        self.max_offset = self.get_parameter('max_offset').value
        self.min_interval = self.get_parameter('min_interval').value

        self.pos = None      # aktualne pozycje (po nazwach)
        self.target = None   # zadana pozycja wybranego stawu
        self.start = None
        self.last_sent = self.get_clock().now()

        self.pub = self.create_publisher(
            JointTrajectory, self.get_parameter('topic').value, 10)
        self.create_subscription(JointState, '/joint_states',
                                 self.on_joint_state, 10)
        self.create_subscription(String, '/control_command',
                                 self.on_command, 10)
        if self.get_parameter('test_on_start').value:
            self.create_timer(1.0, self.test_once)
        self._tested = False

    def on_joint_state(self, msg):
        self.pos = dict(zip(msg.name, msg.position))
        if self.target is None and self.joint in self.pos:
            self.target = self.start = self.pos[self.joint]
            self.get_logger().info(
                f'Pozycja startowa {self.joint}: {self.start:.3f} rad')

    def on_command(self, msg):
        if self.target is None:
            self.get_logger().warning('Brak /joint_states - ignoruje')
            return
        now = self.get_clock().now()
        if (now - self.last_sent).nanoseconds / 1e9 < self.min_interval:
            return
        cmd = msg.data.strip().lower()
        if cmd == 'up':
            delta = self.step
        elif cmd == 'down':
            delta = -self.step
        else:
            self.get_logger().warning(f'Nieznana komenda: {cmd}')
            return
        new = self.target + delta
        new = max(self.start - self.max_offset,
                  min(self.start + self.max_offset, new))
        self.target = new
        self.send(new)
        self.last_sent = now

    def send(self, value):
        positions = [self.pos.get(j, 0.0) for j in JOINTS]
        positions[JOINTS.index(self.joint)] = value
        point = JointTrajectoryPoint()
        point.positions = positions
        secs = int(self.move_time)
        point.time_from_start = Duration(
            sec=secs, nanosec=int((self.move_time - secs) * 1e9))
        traj = JointTrajectory()
        traj.joint_names = JOINTS
        traj.points = [point]
        self.pub.publish(traj)
        self.get_logger().info(f'{self.joint} -> {value:.3f} rad')

    def test_once(self):
        if self._tested or self.target is None:
            return
        self._tested = True
        self.target = self.start + self.step
        self.send(self.target)


def main():
    rclpy.init()
    node = ArmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

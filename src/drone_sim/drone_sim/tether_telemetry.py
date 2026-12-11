
import math
import threading

from gz.msgs10.model_pb2 import Model
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class TetherTelemetry(Node):

    def __init__(self, model_name='x500_tethered', node_name='tether_telemetry'):
        super().__init__(node_name)

        # ==================================================
        # CONFIGURATION
        # ==================================================

        # Tether frame names; Gazebo may prepend model scopes.
        self.ROOT_FRAME = 'tether_root'
        self.FIRST_SEGMENT_FRAME = 'segment_1'

        # Tip joint name
        self.TIP_JOINT = 'tip_joint'

        # Protect shared telemetry state
        self.lock = threading.Lock()

        # Latest readings
        self.quaternion_joint_1 = None
        self.tip_angles = None

        # ==================================================
        # GAZEBO POSE SUBSCRIPTION
        # ==================================================

        self.gz_node = GazeboNode()

        self.TOPICO_POSES = '/world/default/pose/info'
        self.TOPICO_JOINT_STATE = (
            f'/world/default/model/{model_name}/joint_state'
        )

        self.subscription_poses = self.gz_node.subscribe(
            Pose_V,
            self.TOPICO_POSES,
            self.pose_callback
        )

        if not self.subscription_poses:
            raise RuntimeError(
                'Could not subscribe to the Gazebo pose topic.'
            )

        self.joint_subscription = self.gz_node.subscribe(
            Model,
            self.TOPICO_JOINT_STATE,
            self.joint_callback
        )

        if not self.joint_subscription:
            raise RuntimeError(
                'Could not subscribe to the joint state topic.'
            )

        # ==================================================
        # ROS 2 PUBLISHER
        # ==================================================

        self.publisher = self.create_publisher(
            Float64MultiArray,
            '/tether_angles',
            10
        )

        # Publish at 50 Hz
        self.timer = self.create_timer(
            0.02,
            self.publish_telemetry
        )

        self.get_logger().info(
            'Tether telemetry node started.'
        )

        self.get_logger().info(
            'Monitoring only joint_1 and tip_joint.'
        )

    # ======================================================
    # QUATERNION OPERATIONS
    # ======================================================

    def quaternion_conjugate(self, q):

        x, y, z, w = q

        return (-x, -y, -z, w)

    def quaternion_multiply(self, q1, q2):

        x1, y1, z1, w1 = q1
        x2, y2, z2, w2 = q2

        x = w1*x2 + x1*w2 + y1*z2 - z1*y2
        y = w1*y2 - x1*z2 + y1*w2 + z1*x2
        z = w1*z2 + x1*y2 - y1*x2 + z1*w2
        w = w1*w2 - x1*x2 - y1*y2 - z1*z2

        return (x, y, z, w)

    # ======================================================
    # POSE CALLBACK
    # ======================================================

    def find_pose(self, poses, frame_name):

        for pose in poses:
            if (
                pose.name == frame_name
                or pose.name.endswith(f'::{frame_name}')
                or pose.name.endswith(f'/{frame_name}')
            ):
                return pose

        return None

    def pose_callback(self, msg):

        root_pose = self.find_pose(
            msg.pose,
            self.ROOT_FRAME
        )
        segment_pose = self.find_pose(
            msg.pose,
            self.FIRST_SEGMENT_FRAME
        )

        if root_pose is None or segment_pose is None:
            return

        # Tether root orientation
        root_rotation = root_pose.orientation

        q_root = (
            root_rotation.x,
            root_rotation.y,
            root_rotation.z,
            root_rotation.w
        )

        # First segment orientation
        segment_rotation = segment_pose.orientation

        q_segment = (
            segment_rotation.x,
            segment_rotation.y,
            segment_rotation.z,
            segment_rotation.w
        )

        # Relative quaternion:
        # q_rel = conjugate(q_root) * q_segment

        q_root_inv = self.quaternion_conjugate(q_root)

        q_rel = self.quaternion_multiply(
            q_root_inv,
            q_segment
        )

        # Normalize the quaternion
        norma = math.sqrt(sum(v*v for v in q_rel))

        if norma < 1e-12:
            return

        q_rel = tuple(v / norma for v in q_rel)

        with self.lock:
            self.quaternion_joint_1 = q_rel

    # ======================================================
    # JOINT STATE CALLBACK
    # ======================================================

    def joint_callback(self, msg):

        for joint in msg.joint:

            if joint.name == self.TIP_JOINT:

                axis1 = joint.axis1.position
                axis2 = joint.axis2.position

                with self.lock:
                    self.tip_angles = (
                        axis1,
                        axis2
                    )

                break

    # ======================================================
    # TELEMETRY OUTPUT
    # ======================================================

    def publish_telemetry(self):

        with self.lock:

            # Wait for data from both sources
            if self.quaternion_joint_1 is None:
                return

            if self.tip_angles is None:
                return

            quaternion = self.quaternion_joint_1

            axis1, axis2 = self.tip_angles

        # Pack the six values
        result = [
            quaternion[0],  # Quaternion X
            quaternion[1],  # Quaternion Y
            quaternion[2],  # Quaternion Z
            quaternion[3],  # Quaternion W
            axis1,          # Eixo 1 da tip_joint
            axis2           # Eixo 2 da tip_joint
        ]

        message = Float64MultiArray()
        message.data = result

        self.publisher.publish(message)


# ==========================================================
# ENTRY POINT
# ==========================================================

def run_telemetry(model_name, node_name, args=None):

    rclpy.init(args=args)

    node = TetherTelemetry(model_name, node_name)

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    run_telemetry('x500_tethered', 'tether_telemetry', args)


def main_post(args=None):
    run_telemetry('dynamic_tether', 'post_tether_telemetry', args)


if __name__ == '__main__':
    main()

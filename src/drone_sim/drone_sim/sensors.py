import rclpy
from rclpy.node import Node
import math

# Gazebo message types
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import JointState

class TetherSensorReader(Node):
    def __init__(self):
        super().__init__('tether_sensor_reader')

        # Tension subscriber
        self.tension_subscription = self.create_subscription(
            WrenchStamped,
            '/tether_wrench',
            self.tension_callback,
            10)

        # Angle subscriber
        self.angle_subscription = self.create_subscription(
            JointState,
            '/tether_angles',
            self.angles_callback,
            10)

    def tension_callback(self, msg):
        # Read the force components
        fx = msg.wrench.force.x
        fy = msg.wrench.force.y
        fz = msg.wrench.force.z

        # Compute the force magnitude
        resultant_tension = math.sqrt(fx**2 + fy**2 + fz**2)

        self.get_logger().info(f'Resultant tension: {resultant_tension:.3f} N')

    def angles_callback(self, msg):
        # JointState contains joint names and angular positions in radians.
        # Find the matching tether joint indices
        try:
            idx_x = msg.name.index('dynamic_tether::joint_1_x')
            idx_y = msg.name.index('dynamic_tether::joint_1_y')

            roll_rad = msg.position[idx_x]
            pitch_rad = msg.position[idx_y]

            # Convert radians to degrees
            roll_deg = math.degrees(roll_rad)
            pitch_deg = math.degrees(pitch_rad)

            self.get_logger().info(f'Roll: {roll_deg:.2f}°, Pitch: {pitch_deg:.2f}°')

        except ValueError:
            # Joint names may not be available yet
            pass

def main(args=None):
    rclpy.init(args=args)
    leitor = TetherSensorReader()
    rclpy.spin(leitor)
    leitor.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

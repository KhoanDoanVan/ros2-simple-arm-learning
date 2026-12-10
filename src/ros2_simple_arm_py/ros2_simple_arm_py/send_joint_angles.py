import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class JointAnglePublisher(Node):
    def __init__(self):
        super().__init__('initial_pose_publisher')

        # Create a publisher for the '/arm_controller/joint_trajectory' topic
        self.publisher = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10
        )

        # Create the JointTrajectory message
        self.trajectory_command = JointTrajectory()
        joint_names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_joint',
            'left_finger_joint',
            'right_finger_joint'
        ]
        self.trajectory_command.joint_names = joint_names

        # Create a Point
        point = JointTrajectoryPoint()

        point.positions = [-0.45, 0.72, 1.84, -1.0, 0.3, 0.3]
        point.velocities = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]

        # t = sec + nanosec/10^9
        point.time_from_start.sec = 4
        point.time_from_start.nanosec = 0

        # put point into message
        self.trajectory_command.points = [point]


    def send_joint_angles(self):
        self.get_logger().info('Waiting for trajectory subscriber...')

        while rclpy.ok() and self.publisher.get_subscription_count() == 0:
            rclpy.spin_once(
                self,
                timeout_sec=0.1
            )

        if not rclpy.ok():
            return

        # send the command to /arm_controller/joint_trajectory
        self.publisher.publish(self.trajectory_command)
        
        self.get_logger().info('Trajectory command published.')


def main(args=None):
    rclpy.init(args=args)
    node = JointAnglePublisher()

    try:
        node.send_joint_angles()
        # waiting to connect before sending message once
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # release the resource of node and shutdown
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()



if __name__ == '__main__':
    main()
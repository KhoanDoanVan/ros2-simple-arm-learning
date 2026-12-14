import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

import math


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


def inverse_kinematics(
        self,
        coords,
        gripper_status,
        gripper_angle=0.0
):
    '''
    Calculates the joint angles according to the desired TCP coordinate and gripper angle
    :param coords: list, desired [X, Y, Z] TCP coordinates
    :param gripper_status: string, can be `closed` or `open`
    :param gripper_angle: float, gripper angle in world coordinate system (0 = horizontal, pi/2 = vertical)
    :return: list, the list of joint angles, including the 2 gripper fingers
    '''

    x_tcp, y_tcp, z_tcp = coords

    # link lengths
    upper_arm_length = 0.2
    forearm_length = 0.25
    tool_length = 0.175

    # base_link -> shoulder_link (= 0.05) + shoulder_link -> upper_arm_link (= 0.025)
    shoulder_height = 0.075

    # shoulder pan joint
    j0 = math.atan2(y_tcp, x_tcp)

    # distance from the object to the robot position
    radial_tcp = math.hypot(x_tcp, y_tcp)

    # gripper is the corner of straight line with tcp position in horizontal 
    # tool horizontal is the distance from wrist to A
    tool_horizontal = tool_length * math.cos(gripper_angle)

    # tool downward is the distance from A to TCP
    tool_downward = tool_length * math.sin(gripper_angle)

    radial_wrist = radial_tcp - tool_horizontal

    vertical_wrist = z_tcp + tool_downward - shoulder_height

    # distance from shoulder to wrist ~ c
    wrist_distance = math.hypot(radial_wrist, vertical_wrist)

    # max upper_arm (L1) + fore_arm (L2)
    max_reach = upper_arm_length + forearm_length

    # min upper_arm (L1) + fore_arm (L2)
    min_reach = abs(upper_arm_length - forearm_length)

    tolerance = 1e-9

    if (wrist_distance < min_reach - tolerance or wrist_distance > max_reach + tolerance) {
        raise ValueError(
            f'Wrist target is outside geometric reach: '
            f'{wrist_distance:.4f} m'
        )
    }

    alpha = math.atan2(vertical_wrist, radial_wrist)

    cos_gamma = (
        upper_arm_length**2 + wrist_distance**2 - forearm_length**2
    ) / (2.0 * upper_arm_length * wrist_distance)

    # handle numerical error above
    cos_gamma = max(-1.0, min(1.0, cos_gamma))

    # real value
    gamma = math.acos(cos_gamma)

    # shoulder lift joint
    j1 = math.pi / 2.0 - alpha - gamma

    cos_eta = (
        upper_arm_length**2 + forearm_length**2 - wrist_distance**2
    ) / (2.0 * upper_arm_length * forearm_length)

    cos_eta = max(-1.0, min(1.0, cos_eta))
    eta = math.acos(cos_eta)

    # elbow joint
    j2 = math.pi - eta


    # wrist joint
    j3 = math.pi / 2.0 + gripper_angle - j1 - j2

    if gripper_status == 'open':
        finger_position = 0.04
    elif gripper_status == 'closed':
        finger_position = 0.01
    else:
        raise ValueError(
            'gripper_status must be "open" or "closed"'
        )


    joint_positions = [
        j0,
        j1,
        j2,
        j3,
        finger_position,
        finger_position,
    ]

    joint_limits = [
        (-2.0, 2.0),
        (-1.5708, 1.5708),
        (-2.3562, 2.3562),
        (-2.3562, 2.3562),
        (0.0, 0.04),
        (0.0, 0.04),
    ]

    for index, (position, limits) in enumerate(zip(joint_positions, joint_limits)):
        lower, upper = limits

        if not lower <= position <= upper:
            raise ValueError(
                f'Joint {index} target {position:.4f} '
                f'is outside [{lower}, {upper}]'
            )

    return joint_positions
    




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
import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from dynamic_move.ur5e_four_dof_model import UR5eFourDOFModel


class StateCartographer(Node):
    """
    Calcula el estado espacial del manipulador a partir
    de las posiciones articulares simuladas.
    """

    def __init__(self):
        super().__init__('state_cartographer')

        self.model = UR5eFourDOFModel()
        self.number_of_joints = 4

        self.state_subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.state_callback,
            10
        )

        self.pose_publisher = self.create_publisher(
            PoseStamped,
            '/end_effector_pose',
            10
        )

        self.trajectory_publisher = self.create_publisher(
            Path,
            '/trajectory_history',
            10
        )

        self.simulation_state_publisher = self.create_publisher(
            String,
            '/simulation_state',
            10
        )

        self.trajectory = Path()
        self.trajectory.header.frame_id = 'world'

        # Se almacena un punto cada cinco mensajes.
        # Como /joint_states funciona a 50 Hz, la trayectoria
        # se actualiza aproximadamente a 10 Hz.
        self.decimation = 5
        self.message_counter = 0

        # Evita que el mensaje Path crezca indefinidamente.
        self.maximum_path_points = 1500

        self.start_time = self.get_clock().now()
        self.last_log_time = 0.0

        self.get_logger().info(
            'State Cartographer iniciado: calculando la pose 3D del efector final.'
        )

    @staticmethod
    def rotation_matrix_to_quaternion(rotation):
        """
        Convierte una matriz de rotación 3x3 en un cuaternión
        con el orden x, y, z, w.
        """

        matrix = np.asarray(
            rotation,
            dtype=float
        ).reshape(3, 3)

        trace = np.trace(matrix)

        if trace > 0.0:
            scale = 2.0 * np.sqrt(trace + 1.0)

            quaternion_w = 0.25 * scale
            quaternion_x = (
                matrix[2, 1] - matrix[1, 2]
            ) / scale
            quaternion_y = (
                matrix[0, 2] - matrix[2, 0]
            ) / scale
            quaternion_z = (
                matrix[1, 0] - matrix[0, 1]
            ) / scale

        elif (
            matrix[0, 0] > matrix[1, 1]
            and matrix[0, 0] > matrix[2, 2]
        ):
            scale = 2.0 * np.sqrt(
                1.0
                + matrix[0, 0]
                - matrix[1, 1]
                - matrix[2, 2]
            )

            quaternion_w = (
                matrix[2, 1] - matrix[1, 2]
            ) / scale
            quaternion_x = 0.25 * scale
            quaternion_y = (
                matrix[0, 1] + matrix[1, 0]
            ) / scale
            quaternion_z = (
                matrix[0, 2] + matrix[2, 0]
            ) / scale

        elif matrix[1, 1] > matrix[2, 2]:
            scale = 2.0 * np.sqrt(
                1.0
                + matrix[1, 1]
                - matrix[0, 0]
                - matrix[2, 2]
            )

            quaternion_w = (
                matrix[0, 2] - matrix[2, 0]
            ) / scale
            quaternion_x = (
                matrix[0, 1] + matrix[1, 0]
            ) / scale
            quaternion_y = 0.25 * scale
            quaternion_z = (
                matrix[1, 2] + matrix[2, 1]
            ) / scale

        else:
            scale = 2.0 * np.sqrt(
                1.0
                + matrix[2, 2]
                - matrix[0, 0]
                - matrix[1, 1]
            )

            quaternion_w = (
                matrix[1, 0] - matrix[0, 1]
            ) / scale
            quaternion_x = (
                matrix[0, 2] + matrix[2, 0]
            ) / scale
            quaternion_y = (
                matrix[1, 2] + matrix[2, 1]
            ) / scale
            quaternion_z = 0.25 * scale

        quaternion = np.array(
            [
                quaternion_x,
                quaternion_y,
                quaternion_z,
                quaternion_w
            ],
            dtype=float
        )

        quaternion_norm = np.linalg.norm(quaternion)

        if quaternion_norm > 0.0:
            quaternion = quaternion / quaternion_norm

        return quaternion

    def state_callback(self, message):
        """Procesa el estado articular y publica el estado espacial."""

        if len(message.position) < self.number_of_joints:
            self.get_logger().warning(
                'El mensaje /joint_states no contiene cuatro posiciones.'
            )
            return

        joint_position = np.asarray(
            message.position[0:4],
            dtype=float
        )

        robot_points, end_effector = (
            self.model.forward_kinematics(joint_position)
        )

        _, _, link_transforms = self.model.chain_data(
            joint_position
        )

        end_effector_rotation = (
            link_transforms[-1][:3, :3]
        )

        quaternion = self.rotation_matrix_to_quaternion(
            end_effector_rotation
        )

        pose_message = PoseStamped()

        pose_message.header.stamp = (
            self.get_clock().now().to_msg()
        )

        pose_message.header.frame_id = 'world'

        pose_message.pose.position.x = float(
            end_effector[0]
        )

        pose_message.pose.position.y = float(
            end_effector[1]
        )

        pose_message.pose.position.z = float(
            end_effector[2]
        )

        pose_message.pose.orientation.x = float(
            quaternion[0]
        )

        pose_message.pose.orientation.y = float(
            quaternion[1]
        )

        pose_message.pose.orientation.z = float(
            quaternion[2]
        )

        pose_message.pose.orientation.w = float(
            quaternion[3]
        )

        self.pose_publisher.publish(
            pose_message
        )

        self.message_counter += 1

        if self.message_counter >= self.decimation:
            self.message_counter = 0

            self.trajectory.poses.append(
                pose_message
            )

            if (
                len(self.trajectory.poses)
                > self.maximum_path_points
            ):
                self.trajectory.poses.pop(0)

        self.trajectory.header.stamp = (
            pose_message.header.stamp
        )

        self.trajectory_publisher.publish(
            self.trajectory
        )

        status_message = String()
        status_message.data = (
            'RUNNING | 4 GDL | '
            'Puntos de trayectoria: {}'.format(
                len(self.trajectory.poses)
            )
        )

        self.simulation_state_publisher.publish(
            status_message
        )

        current_time = self.get_clock().now()

        elapsed_time = (
            current_time - self.start_time
        ).nanoseconds * 1.0e-9

        if elapsed_time - self.last_log_time >= 2.0:
            self.last_log_time = elapsed_time

            self.get_logger().info(
                'Efector final [m]: '
                'x={:.3f}, y={:.3f}, z={:.3f} | '
                'Trayectoria: {} puntos'.format(
                    end_effector[0],
                    end_effector[1],
                    end_effector[2],
                    len(self.trajectory.poses)
                )
            )


def main(args=None):
    rclpy.init(args=args)

    node = StateCartographer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

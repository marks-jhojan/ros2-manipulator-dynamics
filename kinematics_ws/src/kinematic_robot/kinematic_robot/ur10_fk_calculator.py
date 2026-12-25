import json
import math

import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class UR10FKCalculator(Node):
    def __init__(self):
        super().__init__('ur10_fk_calculator')

        self.subscription = self.create_subscription(
            String,
            '/ur10_fk_input',
            self.input_callback,
            10
        )

        self.publisher = self.create_publisher(
            String,
            '/ur10_fk_result',
            10
        )

        self.get_logger().info('Nodo 2 FK iniciado: ur10_fk_calculator')

    def dh_matrix(self, a, d, alpha, theta):
        ct = math.cos(theta)
        st = math.sin(theta)
        ca = math.cos(alpha)
        sa = math.sin(alpha)

        return np.array([
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0]
        ])

    def translation_z(self, z):
        T = np.eye(4)
        T[2, 3] = z
        return T

    def calculate_fk(self, base_height, l1, l2, q1, q2):
        frames = []

        # Base fija
        T = np.eye(4)
        frames.append({
            'name': 'Base fija',
            'position': [0.0, 0.0, 0.0]
        })

        # Anclaje fijo sobre la base
        T = T @ self.translation_z(base_height)
        frames.append({
            'name': 'Anclaje',
            'position': [
                float(T[0, 3]),
                float(T[1, 3]),
                float(T[2, 3])
            ]
        })

        # Eslabón 1: DH(a=l1, d=0, alpha=0, theta=q1)
        A1 = self.dh_matrix(l1, 0.0, 0.0, q1)
        T = T @ A1
        frames.append({
            'name': 'Fin eslabon 1',
            'position': [
                float(T[0, 3]),
                float(T[1, 3]),
                float(T[2, 3])
            ]
        })

        # Eslabón 2: DH(a=l2, d=0, alpha=0, theta=q2)
        A2 = self.dh_matrix(l2, 0.0, 0.0, q2)
        T = T @ A2
        frames.append({
            'name': 'Efector final',
            'position': [
                float(T[0, 3]),
                float(T[1, 3]),
                float(T[2, 3])
            ]
        })

        return T, frames

    def input_callback(self, msg):
        try:
            input_data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error('Error al leer /ur10_fk_input')
            return

        robot_name = input_data.get('robot_name', 'UR10_reducido_2R')
        model = input_data.get('model', {})
        joint_angles = input_data.get('joint_angles', [])

        if len(joint_angles) < 2:
            self.get_logger().warn('Faltan q1 y q2.')
            return

        base_height = float(model.get('base_height', 0.1273))
        l1 = float(model.get('l1', 0.612))
        l2 = float(model.get('l2', 0.5723))

        q1 = float(joint_angles[0])
        q2 = float(joint_angles[1])

        T, frames = self.calculate_fk(base_height, l1, l2, q1, q2)

        end_effector_position = frames[-1]['position']

        result = {
            'robot_name': robot_name,
            'method': 'FK_DH_modelo_reducido_2R',
            'motion_mode': input_data.get('motion_mode', 'fixed'),
            'model': model,
            'joint_angles': [q1, q2],
            'joint_angles_deg': [
                math.degrees(q1),
                math.degrees(q2)
            ],
            'frames': frames,
            'end_effector_position': end_effector_position,
            'T_final': T.tolist()
        }

        output_msg = String()
        output_msg.data = json.dumps(result)

        self.publisher.publish(output_msg)

        x, y, z = end_effector_position
        self.get_logger().info(
            f'FK result -> x={x:.3f}, y={y:.3f}, z={z:.3f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = UR10FKCalculator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
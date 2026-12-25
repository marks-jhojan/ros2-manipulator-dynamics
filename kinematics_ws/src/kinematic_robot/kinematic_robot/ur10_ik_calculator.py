import json
import math

import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class UR10IKCalculator(Node):
    def __init__(self):
        super().__init__('ur10_ik_calculator')

        self.subscription = self.create_subscription(
            String,
            '/ur10_ik_input',
            self.input_callback,
            10
        )

        self.publisher = self.create_publisher(
            String,
            '/ur10_ik_result',
            10
        )

        self.declare_parameter('q1_min_deg', -180.0)
        self.declare_parameter('q1_max_deg', 180.0)
        self.declare_parameter('q2_min_deg', -180.0)
        self.declare_parameter('q2_max_deg', 180.0)

        self.declare_parameter('coarse_steps', 121)
        self.declare_parameter('fine_steps', 81)

        self.declare_parameter('max_allowed_error', 0.03)

        self.get_logger().info('Nodo 2 IK iniciado: ur10_ik_calculator')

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

    def forward_kinematics(self, base_height, l1, l2, q1, q2):
        frames = []

        T = np.eye(4)
        frames.append({
            'name': 'Base fija',
            'position': [0.0, 0.0, 0.0]
        })

        T = T @ self.translation_z(base_height)
        frames.append({
            'name': 'Anclaje',
            'position': [
                float(T[0, 3]),
                float(T[1, 3]),
                float(T[2, 3])
            ]
        })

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

    def search_best_solution(self, base_height, l1, l2, target):
        q1_min = math.radians(float(self.get_parameter('q1_min_deg').value))
        q1_max = math.radians(float(self.get_parameter('q1_max_deg').value))
        q2_min = math.radians(float(self.get_parameter('q2_min_deg').value))
        q2_max = math.radians(float(self.get_parameter('q2_max_deg').value))

        coarse_steps = int(self.get_parameter('coarse_steps').value)
        fine_steps = int(self.get_parameter('fine_steps').value)

        target_np = np.array(target, dtype=float)

        best_q1 = 0.0
        best_q2 = 0.0
        best_error = float('inf')
        best_T = None
        best_frames = None

        q1_values = np.linspace(q1_min, q1_max, coarse_steps)
        q2_values = np.linspace(q2_min, q2_max, coarse_steps)

        for q1 in q1_values:
            for q2 in q2_values:
                T, frames = self.forward_kinematics(base_height, l1, l2, q1, q2)
                position = np.array(frames[-1]['position'], dtype=float)
                error = float(np.linalg.norm(position - target_np))

                if error < best_error:
                    best_error = error
                    best_q1 = float(q1)
                    best_q2 = float(q2)
                    best_T = T
                    best_frames = frames

        q1_step = (q1_max - q1_min) / max(coarse_steps - 1, 1)
        q2_step = (q2_max - q2_min) / max(coarse_steps - 1, 1)

        q1_fine_min = max(q1_min, best_q1 - q1_step)
        q1_fine_max = min(q1_max, best_q1 + q1_step)
        q2_fine_min = max(q2_min, best_q2 - q2_step)
        q2_fine_max = min(q2_max, best_q2 + q2_step)

        q1_fine_values = np.linspace(q1_fine_min, q1_fine_max, fine_steps)
        q2_fine_values = np.linspace(q2_fine_min, q2_fine_max, fine_steps)

        for q1 in q1_fine_values:
            for q2 in q2_fine_values:
                T, frames = self.forward_kinematics(base_height, l1, l2, q1, q2)
                position = np.array(frames[-1]['position'], dtype=float)
                error = float(np.linalg.norm(position - target_np))

                if error < best_error:
                    best_error = error
                    best_q1 = float(q1)
                    best_q2 = float(q2)
                    best_T = T
                    best_frames = frames

        return best_q1, best_q2, best_error, best_T, best_frames

    def input_callback(self, msg):
        try:
            input_data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error('Error al leer /ur10_ik_input')
            return

        robot_name = input_data.get('robot_name', 'UR10_reducido_2R')
        model = input_data.get('model', {})
        target_position = input_data.get('target_position', None)

        if target_position is None or len(target_position) < 3:
            self.get_logger().warn('Punto objetivo incompleto.')
            return

        base_height = float(model.get('base_height', 0.1273))
        l1 = float(model.get('l1', 0.612))
        l2 = float(model.get('l2', 0.5723))

        target_position = [
            float(target_position[0]),
            float(target_position[1]),
            float(target_position[2])
        ]

        q1, q2, error, T, frames = self.search_best_solution(
            base_height,
            l1,
            l2,
            target_position
        )

        max_allowed_error = float(self.get_parameter('max_allowed_error').value)
        reachable = bool(error <= max_allowed_error)

        result = {
            'robot_name': robot_name,
            'method': 'IK_numerica_DH_modelo_reducido_2R',
            'target_mode': input_data.get('target_mode', 'fixed'),
            'model': model,
            'target_position': target_position,
            'joint_angles_solution': [q1, q2],
            'joint_angles_solution_deg': [
                math.degrees(q1),
                math.degrees(q2)
            ],
            'frames': frames,
            'end_effector_position': frames[-1]['position'],
            'error': float(error),
            'max_allowed_error': max_allowed_error,
            'reachable': reachable,
            'T_final': T.tolist()
        }

        output_msg = String()
        output_msg.data = json.dumps(result)

        self.publisher.publish(output_msg)

        x, y, z = frames[-1]['position']

        if reachable:
            self.get_logger().info(
                f'IK result -> q1={math.degrees(q1):.2f} deg, '
                f'q2={math.degrees(q2):.2f} deg, '
                f'pos=({x:.3f}, {y:.3f}, {z:.3f}), error={error:.4f} m'
            )
        else:
            self.get_logger().warn(
                f'Mejor aproximacion -> pos=({x:.3f}, {y:.3f}, {z:.3f}), '
                f'error={error:.4f} m'
            )


def main(args=None):
    rclpy.init(args=args)
    node = UR10IKCalculator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
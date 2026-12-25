import json

import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class UR10IKPlotter(Node):
    def __init__(self):
        super().__init__('ur10_ik_plotter')

        self.subscription = self.create_subscription(
            String,
            '/ur10_ik_result',
            self.result_callback,
            10
        )

        self.robot_name = 'UR10_reducido_2R'
        self.frames = []
        self.target_position = None
        self.joint_angles_deg = []
        self.error = None
        self.reachable = False
        self.target_mode = 'fixed'

        plt.ion()
        self.fig = plt.figure()
        self.ax = self.fig.add_subplot(111, projection='3d')

        self.timer = self.create_timer(0.1, self.update_plot)

        self.get_logger().info('Nodo 3 IK iniciado: ur10_ik_plotter')

    def result_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error('Error al leer /ur10_ik_result')
            return

        self.robot_name = data.get('robot_name', 'UR10_reducido_2R')
        self.frames = data.get('frames', [])
        self.target_position = data.get('target_position', None)
        self.joint_angles_deg = data.get('joint_angles_solution_deg', [])
        self.error = data.get('error', None)
        self.reachable = data.get('reachable', False)
        self.target_mode = data.get('target_mode', 'fixed')

    def update_plot(self):
        if len(self.frames) == 0:
            return

        xs = []
        ys = []
        zs = []

        for frame in self.frames:
            x, y, z = frame['position']
            xs.append(x)
            ys.append(y)
            zs.append(z)

        self.ax.clear()

        self.ax.plot(xs[0:2], ys[0:2], zs[0:2], marker='o', linewidth=5, label='Base y anclaje')
        self.ax.plot(xs[1:3], ys[1:3], zs[1:3], marker='o', linewidth=5, label='Eslabon 1 - GDL 1')
        self.ax.plot(xs[2:4], ys[2:4], zs[2:4], marker='o', linewidth=5, label='Eslabon 2 - GDL 2')

        self.ax.scatter(xs[0], ys[0], zs[0], marker='s', s=100, label='Base fija')
        self.ax.scatter(xs[1], ys[1], zs[1], marker='^', s=100, label='Anclaje')
        self.ax.scatter(xs[-1], ys[-1], zs[-1], marker='o', s=100, label='Punto alcanzado')

        if self.target_position is not None:
            tx, ty, tz = self.target_position

            self.ax.scatter(tx, ty, tz, marker='x', s=140, label='Punto objetivo')

            self.ax.plot(
                [xs[-1], tx],
                [ys[-1], ty],
                [zs[-1], tz],
                linestyle='--',
                linewidth=2,
                label='Error'
            )

        for frame in self.frames:
            name = frame['name']
            x, y, z = frame['position']
            self.ax.text(x + 0.03, y + 0.03, z + 0.03, name, fontsize=9)

        title = f'Cinematica inversa DH - {self.robot_name} | modo {self.target_mode}'

        if len(self.joint_angles_deg) >= 2:
            title += f'\nq1={self.joint_angles_deg[0]:.2f}°, q2={self.joint_angles_deg[1]:.2f}°'

        if self.error is not None:
            title += f' | error={self.error:.4f} m'

        if self.reachable:
            title += ' | alcanzable'
        else:
            title += ' | mejor aproximacion'

        self.ax.set_title(title)
        self.ax.set_xlabel('X [m]')
        self.ax.set_ylabel('Y [m]')
        self.ax.set_zlabel('Z [m]')

        self.ax.set_xlim(-1.4, 1.4)
        self.ax.set_ylim(-1.4, 1.4)
        self.ax.set_zlim(0.0, 0.5)

        self.ax.grid(True)
        self.ax.legend()

        plt.pause(0.001)


def main(args=None):
    rclpy.init(args=args)
    node = UR10IKPlotter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()
    plt.close('all')


if __name__ == '__main__':
    main()
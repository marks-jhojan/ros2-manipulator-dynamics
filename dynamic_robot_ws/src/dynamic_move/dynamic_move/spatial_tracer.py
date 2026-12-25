import numpy as np

import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Path
from sensor_msgs.msg import JointState

from dynamic_move.ur5e_four_dof_model import UR5eFourDOFModel


class SpatialTracer(Node):
    """
    Visualizador tridimensional del UR5e reducido a 4 GDL.

    Representa la postura instantánea del manipulador y la
    trayectoria recorrida por el efector final.
    """

    def __init__(self):
        super().__init__('spatial_tracer')

        self.model = UR5eFourDOFModel()
        self.number_of_joints = 4

        self.joint_subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        self.path_subscription = self.create_subscription(
            Path,
            '/trajectory_history',
            self.path_callback,
            10
        )

        self.current_position = np.array(
            [-0.40, -0.87, 0.62, -0.43],
            dtype=float
        )

        self.trajectory_points = np.empty(
            (0, 3),
            dtype=float
        )

        self.state_received = False

        self.figure = plt.figure(
            figsize=(9, 7)
        )

        self.axis = self.figure.add_subplot(
            111,
            projection='3d'
        )

        self.robot_line, = self.axis.plot(
            [],
            [],
            [],
            color='royalblue',
            linewidth=5,
            marker='o',
            markersize=8,
            label='Manipulador UR5e reducido'
        )

        self.path_line, = self.axis.plot(
            [],
            [],
            [],
            color='crimson',
            linewidth=2,
            label='Trayectoria del efector final'
        )

        self.end_effector_point, = self.axis.plot(
            [],
            [],
            [],
            color='darkorange',
            marker='*',
            markersize=15,
            linestyle='None',
            label='Efector final'
        )

        self.axis.set_title(
            'Simulación dinámica del manipulador UR5e de 4 GDL'
        )

        self.axis.set_xlabel('Eje X [m]')
        self.axis.set_ylabel('Eje Y [m]')
        self.axis.set_zlabel('Eje Z [m]')

        self.axis.set_xlim(-1.0, 0.5)
        self.axis.set_ylim(-0.8, 0.8)
        self.axis.set_zlim(0.0, 1.2)

        self.axis.view_init(
            elev=25,
            azim=40
        )

        self.axis.grid(True)

        self.axis.legend(
            loc='upper left'
        )


        self.information_text = self.axis.text2D(
            0.02,
            0.02,
            'Esperando datos articulares...',
            transform=self.axis.transAxes
        )

        self.figure.tight_layout()

        plt.ion()
        plt.show(block=False)

        # Actualización visual aproximada de 20 Hz.
        self.visualization_timer = self.create_timer(
            0.05,
            self.update_visualization
        )

        self.get_logger().info(
            'Spatial Tracer iniciado: visualización 3D activa.'
        )

    def joint_state_callback(self, message):
        """Recibe las posiciones actuales de las cuatro articulaciones."""

        if len(message.position) < self.number_of_joints:
            return

        self.current_position = np.asarray(
            message.position[0:4],
            dtype=float
        )

        self.state_received = True

    def path_callback(self, message):
        """Recibe el historial de posiciones del efector final."""

        if len(message.poses) == 0:
            return

        points = []

        for pose_stamped in message.poses:
            points.append(
                [
                    pose_stamped.pose.position.x,
                    pose_stamped.pose.position.y,
                    pose_stamped.pose.position.z
                ]
            )

        self.trajectory_points = np.asarray(
            points,
            dtype=float
        )

    def update_visualization(self):
        """Actualiza la configuración del robot y su trayectoria."""

        if not self.state_received:
            self.figure.canvas.flush_events()
            return

        robot_points, end_effector = (
            self.model.forward_kinematics(
                self.current_position
            )
        )

        self.robot_line.set_data(
            robot_points[:, 0],
            robot_points[:, 1]
        )

        self.robot_line.set_3d_properties(
            robot_points[:, 2]
        )

        self.end_effector_point.set_data(
            [end_effector[0]],
            [end_effector[1]]
        )

        self.end_effector_point.set_3d_properties(
            [end_effector[2]]
        )

        if len(self.trajectory_points) > 0:
            self.path_line.set_data(
                self.trajectory_points[:, 0],
                self.trajectory_points[:, 1]
            )

            self.path_line.set_3d_properties(
                self.trajectory_points[:, 2]
            )

        position_degrees = np.rad2deg(
            self.current_position
        )

        self.information_text.set_text(
            'Efector final: '
            'x={:.3f} m, y={:.3f} m, z={:.3f} m\n'
            'Articulaciones [°]: '
            '{:.1f}, {:.1f}, {:.1f}, {:.1f}\n'
            'Puntos de trayectoria: {}'.format(
                end_effector[0],
                end_effector[1],
                end_effector[2],
                position_degrees[0],
                position_degrees[1],
                position_degrees[2],
                position_degrees[3],
                len(self.trajectory_points)
            )
        )

        self.figure.canvas.draw_idle()
        self.figure.canvas.flush_events()

    def destroy_node(self):
        """Cierra correctamente la ventana de Matplotlib."""

        plt.ioff()
        plt.close(self.figure)

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = SpatialTracer()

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


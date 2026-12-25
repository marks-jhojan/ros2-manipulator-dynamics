import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


class UR10FKPublisher(Node):
    def __init__(self):
        super().__init__('ur10_fk_publisher')

        self.publisher = self.create_publisher(String, '/ur10_fk_input', 10)

        # Servicio opcional para pausar/reanudar la simulación de FK.
        # data=True  -> pausa
        # data=False -> reanuda
        self.pause_service = self.create_service(
            SetBool,
            '/ur10_fk_pause',
            self.pause_callback
        )

        self.declare_parameter('robot_name', 'UR10_reducido_2R')

        # Modelo reducido basado en dimensiones reales del UR10.
        self.declare_parameter('base_height', 0.1273)
        self.declare_parameter('l1', 0.612)
        self.declare_parameter('l2', 0.5723)

        # fixed o animated
        self.declare_parameter('motion_mode', 'fixed')

        # Modo fixed
        self.declare_parameter('q1_deg', 30.0)
        self.declare_parameter('q2_deg', 45.0)

        # Modo animated
        self.declare_parameter('q1_amplitude_deg', 70.0)
        self.declare_parameter('q2_amplitude_deg', 60.0)

        self.declare_parameter('timer_period', 0.1)

        self.t = 0.0
        self.paused = False

        timer_period = float(self.get_parameter('timer_period').value)
        self.timer = self.create_timer(timer_period, self.publish_data)

        self.get_logger().info('Nodo 1 FK iniciado: ur10_fk_publisher')
        self.get_logger().info('Servicio disponible: /ur10_fk_pause')

    def pause_callback(self, request, response):
        self.paused = bool(request.data)

        if self.paused:
            response.success = True
            response.message = 'Cinematica directa pausada.'
            self.get_logger().warn('Simulacion FK pausada.')
        else:
            response.success = True
            response.message = 'Cinematica directa reanudada.'
            self.get_logger().info('Simulacion FK reanudada.')

        return response

    def publish_data(self):
        # Al pausar se detiene la publicación de nuevos datos.
        # El visualizador conserva la última configuración recibida.
        if self.paused:
            return

        robot_name = self.get_parameter('robot_name').value

        base_height = float(self.get_parameter('base_height').value)
        l1 = float(self.get_parameter('l1').value)
        l2 = float(self.get_parameter('l2').value)

        motion_mode = str(self.get_parameter('motion_mode').value)

        if motion_mode == 'animated':
            q1_amp = math.radians(float(self.get_parameter('q1_amplitude_deg').value))
            q2_amp = math.radians(float(self.get_parameter('q2_amplitude_deg').value))

            q1 = q1_amp * math.sin(self.t)
            q2 = q2_amp * math.cos(self.t)
        else:
            q1_deg = float(self.get_parameter('q1_deg').value)
            q2_deg = float(self.get_parameter('q2_deg').value)

            q1 = math.radians(q1_deg)
            q2 = math.radians(q2_deg)

        data = {
            'robot_name': robot_name,
            'method': 'FK_DH_modelo_reducido_2R',
            'motion_mode': motion_mode,
            'paused': self.paused,
            'units': {
                'length': 'm',
                'angle': 'rad'
            },
            'model': {
                'base_height': base_height,
                'l1': l1,
                'l2': l2
            },
            'joint_angles': [q1, q2],
            'joint_angles_deg': [
                math.degrees(q1),
                math.degrees(q2)
            ]
        }

        msg = String()
        msg.data = json.dumps(data)

        self.publisher.publish(msg)

        self.get_logger().info(
            f'FK -> modo={motion_mode}, q1={math.degrees(q1):.2f} deg, '
            f'q2={math.degrees(q2):.2f} deg'
        )

        self.t += 0.1


def main(args=None):
    rclpy.init(args=args)
    node = UR10FKPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

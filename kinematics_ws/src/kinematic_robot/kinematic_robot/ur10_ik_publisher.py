import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


class UR10IKPublisher(Node):
    def __init__(self):
        super().__init__('ur10_ik_publisher')

        self.publisher = self.create_publisher(String, '/ur10_ik_input', 10)

        # Servicio opcional para pausar/reanudar la simulación de IK.
        # data=True  -> pausa
        # data=False -> reanuda
        self.pause_service = self.create_service(
            SetBool,
            '/ur10_ik_pause',
            self.pause_callback
        )

        self.declare_parameter('robot_name', 'UR10_reducido_2R')

        self.declare_parameter('base_height', 0.1273)
        self.declare_parameter('l1', 0.612)
        self.declare_parameter('l2', 0.5723)

        # fixed o animated
        self.declare_parameter('target_mode', 'fixed')

        # Punto fijo
        self.declare_parameter('target_x', 0.70)
        self.declare_parameter('target_y', 0.20)
        self.declare_parameter('target_z', 0.1273)

        # Trayectoria animada alcanzable
        self.declare_parameter('center_x', 0.65)
        self.declare_parameter('center_y', 0.00)
        self.declare_parameter('radius', 0.25)

        self.declare_parameter('timer_period', 0.2)

        self.t = 0.0
        self.paused = False

        timer_period = float(self.get_parameter('timer_period').value)
        self.timer = self.create_timer(timer_period, self.publish_data)

        self.get_logger().info('Nodo 1 IK iniciado: ur10_ik_publisher')
        self.get_logger().info('Servicio disponible: /ur10_ik_pause')

    def pause_callback(self, request, response):
        self.paused = bool(request.data)

        if self.paused:
            response.success = True
            response.message = 'Cinematica inversa pausada.'
            self.get_logger().warn('Simulacion IK pausada.')
        else:
            response.success = True
            response.message = 'Cinematica inversa reanudada.'
            self.get_logger().info('Simulacion IK reanudada.')

        return response

    def publish_data(self):
        # Al pausar se detiene la publicación de nuevos objetivos.
        # El calculador y el visualizador conservan el último resultado recibido.
        if self.paused:
            return

        robot_name = self.get_parameter('robot_name').value

        base_height = float(self.get_parameter('base_height').value)
        l1 = float(self.get_parameter('l1').value)
        l2 = float(self.get_parameter('l2').value)

        target_mode = str(self.get_parameter('target_mode').value)

        if target_mode == 'animated':
            center_x = float(self.get_parameter('center_x').value)
            center_y = float(self.get_parameter('center_y').value)
            radius = float(self.get_parameter('radius').value)

            target_x = center_x + radius * math.cos(self.t)
            target_y = center_y + radius * math.sin(self.t)
            target_z = base_height
        else:
            target_x = float(self.get_parameter('target_x').value)
            target_y = float(self.get_parameter('target_y').value)
            target_z = float(self.get_parameter('target_z').value)

        data = {
            'robot_name': robot_name,
            'method': 'IK_numerica_DH_modelo_reducido_2R',
            'target_mode': target_mode,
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
            'target_position': [
                target_x,
                target_y,
                target_z
            ]
        }

        msg = String()
        msg.data = json.dumps(data)

        self.publisher.publish(msg)

        self.get_logger().info(
            f'IK -> modo={target_mode}, target=({target_x:.3f}, {target_y:.3f}, {target_z:.3f})'
        )

        self.t += 0.2


def main(args=None):
    rclpy.init(args=args)
    node = UR10IKPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

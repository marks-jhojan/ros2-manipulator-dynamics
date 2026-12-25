import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

class PublicadorCelda(Node):
    def __init__(self):
        super().__init__('publicador_celda')
        self.pub_abb = self.create_publisher(Twist, '/abb/cmd_vel_sim', 10)
        self.pub_mycobot = self.create_publisher(Twist, '/mycobot/cmd_vel_sim', 10)
        self.sub_emergencia = self.create_subscription(Bool, '/celda/emergency_stop', self.cb_emergencia, 10)
        self.timer = self.create_timer(0.5, self.publicar)
        self.modo_habilitado = True
        self.contador = 0

    def cb_emergencia(self, msg):
        self.modo_habilitado = not msg.data
        estado = 'habilitado' if self.modo_habilitado else 'detenido'
        self.get_logger().warn(f'Estado de celda: {estado}')

    def publicar(self):
        if not self.modo_habilitado:
            return
        msg1 = Twist()
        msg1.linear.x = 0.1
        msg1.angular.z = 0.05
        msg2 = Twist()
        msg2.linear.x = 0.05
        msg2.angular.z = -0.03
        self.pub_abb.publish(msg1)
        self.pub_mycobot.publish(msg2)
        self.get_logger().info(f'Publicando ciclo {self.contador}')
        self.contador += 1

def main():
    rclpy.init()
    node = PublicadorCelda()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

class SurveillanceSubscriber(Node):
    def __init__(self):
        super().__init__('surveillance_subscriber')
        self.subs = self.create_subscription(Twist,'geometry_nsgs/Point',self.listener_callback, 10)

    def listener_callback(self, msg):
        if msg.angular.x == 1.0:
            state = 'Patrullando'
        else:
            state = 'Retorno a base'

        self.get_logger().info(f'Posicion: {msg.linear.x} x,  {msg.linear.y} y, {msg.linear.z} z \nEstado: {state}')

def main(args=None):
    rclpy.init(args=args)
    nodo = SurveillanceSubscriber()
    rclpy.spin(nodo)
    nodo.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()



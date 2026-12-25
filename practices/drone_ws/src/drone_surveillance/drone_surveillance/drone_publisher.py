import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class DronePublisher(Node):
    def __init__(self):
        super().__init__('drone_publisher')
        self.publisher_ = self.create_publisher(Twist, 'geometry_msgs/Point', 10)
        self.posicion = self.create_subscription(Twist, 'drone/Data', self.subscriptor, 10)
        self.pos = Twist()
        self.timer = self.create_timer(1.0, self.publicar)

    def subscriptor(self, msg):
        self.pos = msg

    def publicar(self):
        self.publisher_.publish(self.pos)
        self.get_logger().info(f'Drone ubicado en coordenadas {self.pos.linear.x} x, {self.pos.linear.y} y, {self.pos.linear.z} z.')

def main(args=None):
    rclpy.init(args=args)
    nodo = DronePublisher()
    rclpy.spin(nodo)
    nodo.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
import random

class InspectorSubscriber(Node):
    def __init__(self):
        super().__init__('inspector_subscriber')
        self.subscription = self.create_subscription(Image,'camera/image_raw',self.listener_callback, 10)
        self.result_publisher = self.create_publisher(Bool, 'product_defective', 10)

    def listener_callback(self, msg):
        self.get_logger().info(f'Imagen recibida: {msg.height}px  por {msg.width}px')
        is_defective = random.choice([True, False])
        result_msg = Bool()
        result_msg.data = is_defective
        self.result_publisher.publish(result_msg)
    
        estado = 'Defectuoso' if is_defective else 'Aprobado'
        self.get_logger().info(f'Producto inspeccionado: {estado}')

def main(args=None):
    rclpy.init(args=args)
    nodo = InspectorSubscriber()
    rclpy.spin(nodo)
    nodo.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
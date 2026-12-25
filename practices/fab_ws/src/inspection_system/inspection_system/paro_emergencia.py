import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool
from std_msgs.msg import Bool

class ParoEmergencia(Node):
    def __init__(self):
        super().__init__('paro_emergencia')
        self.pub_estado = self.create_publisher(Bool, '/fab/emergency_stop', 10)
        self.srv = self.create_service(SetBool, '/std_srvs/setBool', self.handle_service)
        self.estado = False

    def handle_service(self, request, response):
        self.estado = request.data
        msg = Bool()
        msg.data = self.estado
        self.pub_estado.publish(msg)
        response.success = True
        response.message = 'Sistema de inspeccion deshabilitado' if self.estado else 'Sistema de inspeccion reanudado'
        self.get_logger().warn(response.message)
        return response

def main():
    rclpy.init()
    node = ParoEmergencia()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()






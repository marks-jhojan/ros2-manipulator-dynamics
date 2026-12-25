import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool
from std_msgs.msg import Bool

class ParoEmergencia(Node):
    def __init__(self):
        super().__init__('paro_emergencia')
        self.pub_estado = self.create_publisher(Bool, '/celda/emergency_stop', 10)
        self.srv = self.create_service(SetBool, '/celda/set_emergency', self.cb_servicio)
        self.estado = False

    def cb_servicio(self, request, response):
        self.estado = request.data
        msg = Bool()
        msg.data = self.estado
        self.pub_estado.publish(msg)
        response.success = True
        response.message = 'Paro activado' if self.estado else 'Paro liberado'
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

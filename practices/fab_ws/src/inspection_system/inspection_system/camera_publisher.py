import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool

class CameraPublisher(Node):
    def __init__(self):
        super().__init__('camera_publisher')
        self.publisher_ = self.create_publisher(Image, 'camera/image_raw', 10)
        self.srv = self.create_service(SetBool, 'control_inspection', self.handle_emergency)
        self.timer = self.create_timer(1.0, self.publicar)


    def publicar(self):
        msg =  Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_frame'
        msg.height = 480
        msg.width = 640
        msg.encoding = 'rgb8'
        
        self.publisher_.publish(msg)
        self.get_logger().info(f'Imagen enviada: {msg.height}px x {msg.width}px')

    def handle_emergency(self, request, response):
        if request.data:
            if self.timer.is_canceled():
                self.timer.reset()
            response.success = True
            response.message = 'Modo de emergencia desactivado. Publicación de imágenes reanudada.'
        else:
            if not self.timer.is_canceled():
                self.timer.cancel()
            response.success = True
            response.message = 'Modo de emergencia ACTIVADO. Sistema detenido.'
        
        self.get_logger().warn(response.message)
        return response


def main():
    rclpy.init()
    nodo = CameraPublisher()
    rclpy.spin(nodo)
    nodo.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


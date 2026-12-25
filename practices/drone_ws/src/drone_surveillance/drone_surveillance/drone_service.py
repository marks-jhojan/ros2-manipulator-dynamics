import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool
import random

class DroneService(Node):
    def __init__(self):
        super().__init__('drone_service')
        self.publisher_ = self.create_publisher(Twist, 'drone/Data', 10)
        self.srv = self.create_service(SetBool, 'drone/State', self.handle_emergency)
        self.data = Twist()
        self.timer = self.create_timer(1.0, self.pubData)

    def handle_emergency(self, request, response):
        msg = Twist()
        if request.data:
             msg.linear.x = float(random.randint(0,10))
             msg.linear.y = float(random.randint(0,10))
             msg.linear.z = float(random.randint(0,10))
             msg.angular.x = 1.0
             response.success = True

        else:
             msg.linear.x = 40.0
             msg.linear.y = 70.0
             msg.linear.z = 30.0
             msg.angular.x = 0.0
             response.success = True
        self.data = msg
        return response

    def pubData(self):
        self.publisher_.publish(self.data)

def main():
    rclpy.init()
    nodo = DroneService()
    rclpy.spin(nodo)
    nodo.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()



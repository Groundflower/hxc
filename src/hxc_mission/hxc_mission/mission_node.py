import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')
        self.subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )
        self.send_cmdvel = self.create_publisher(
            Twist,
            '/cmd_vel',
            10,
        )
        self.timer_send_cmdvel = self.create_timer(0.02,self.outl_send)
        self.out_liner_x = 0
        self.out_liner_y = 0
        self.out_angular_z = 0


    def call_send(self):
        msg = Twist()
        msg.linear.x = self.out_liner_x
        msg.linear.y = self.out_liner_y 
        msg.angular.z = self.out_angular_z #rad/s
        self.send_cmdvel.publish(msg)
    
    def calculate_speed(self):
        pass

        

    def odom_callback(self, msg):
        self.get_logger().info(f'x={msg.pose.pose.position.x}')


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from hxc_interfaces.msg import VisionTarget

STATE_IDLE     = 0
STATE_SEARCH   = 1
STATE_APPROACH = 2
STATE_GRASP    = 3

def clamp(val,val_min,val_max):
    if val > val_max:
        return val_max
    if val < val_min:
        return val_min
    return val


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')
        self.subscription_odom = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            1
        )
        self.subscription_vision = self.create_subscription(
                    VisionTarget,
                    '/vision/target',
                    self.vision_callback,
                    1
                )
        self.send_cmdvel = self.create_publisher(
            Twist,
            '/cmd_vel',
            1,
        )
        self.timer_send_cmdvel = self.create_timer(0.02,self.Task50Hz)
        self.out_speed_liner_x = 0
        self.out_speed_liner_y = 0
        self.out_speed_angular_z = 0

        self.target_line_x = 0
        self.target_line_y = 0
        self.target_yaw = 0

        self.kpX = 0.1
        self.kpY = 0.1
        self.kpWZ = 0.1

        self.state = STATE_IDLE
        self.vision_found_cnt = 0      # 连续找到计数
        self.vision_lost_t = 0.0       # 丢目标计时
        self.grasp_t0 = 0.0            # GRASP 开始时间
        self.grasp_sent = False        # 是否已发指令
        self.mech_state = 0            # 来自 /mechanism_status
        self.last_vision_msg = VisionTarget()

    def call_send(self):
        msg = Twist()
        msg.linear.x = self.out_speed_liner_x
        msg.linear.y = self.out_speed_liner_y 
        msg.angular.z = self.out_speed_angular_z #rad/s
        self.send_cmdvel.publish(msg)
    def Task50Hz(self):
            self.tick_state()
            self.call_send()
    def stop(self):
        self.out_speed_liner_x = 0.0
        self.out_speed_liner_y = 0.0
        self.out_speed_angular_z = 0.0
    def slow_turn(self):
        self.out_speed_liner_x = 0.0
        self.out_speed_liner_y = 0.0
        self.out_speed_angular_z = 0.3
    def is_aligned(self):
        if abs(self.target_line_x - self.last_vision_msg.x) < 0.01 and abs(self.target_line_y - self.last_vision_msg.y) < 0.01 and abs(self.target_yaw- self.last_vision_msg.yaw) < 0.01:
            return True
        return False
    def tick_state(self):
        if self.state == STATE_IDLE:
            # start->state = search
            pass
        if self.state == STATE_SEARCH:
            self.slow_turn()
            if self.vision_found_cnt >= 5:
                self.stop()
                self.state = STATE_APPROACH
            self.vision_found_cnt = 0
        if self.state == STATE_APPROACH:
            if self.is_aligned():
                self.stop()
                self.state = STATE_GRASP
            else:
                self.calculate_speed()
        if self.state == STATE_GRASP:
            pass
    def calculate_speed(self):
        xError = self.target_line_x - self.last_vision_msg.x
        yError = self.target_line_y - self.last_vision_msg.y
        wzError = self.target_yaw - self.last_vision_msg.yaw
        self.out_speed_liner_x = clamp(self.kpX * xError , -1,1)
        self.out_speed_liner_y = clamp(self.kpY * yError , -1,1)
        self.out_speed_angular_z = clamp(self.kpWZ * wzError , -1,1)

  
    def vision_callback(self,msg):
        self.last_vision_msg = msg

    def odom_callback(self, msg):
        self.get_logger().info(f'x={msg.pose.pose.position.x}')
        #此处留为状态机判断依据之一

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
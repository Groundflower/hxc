import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge, CvBridgeError
import cv2

# 此节点打算仅收mode和发识别结果，识别交给别的节点
class CvNode(Node):
    def __init__(self):
        super().__init__('cv_node')
        self.bridge = CvBridge()

        # 传感器数据用 SensorDataQoS，避免和发布端 QoS 不匹配
        self.sub = self.create_subscription(
            Image,
            '/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )

        # 如果需要发布处理结果，取消注释
        # self.pub = self.create_publisher(Image, '/cv/result', 10)

        self.get_logger().info('cv_node started')

    def image_callback(self, msg: Image):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            return

        cv2.imshow("raw",cv_img)
        cv2.waitKey(1)
       
        # ---- 发布处理结果（可选） ----
        # out_msg = self.bridge.cv2_to_imgmsg(cv_img, encoding='bgr8')
        # out_msg.header = msg.header
        # self.pub.publish(out_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CvNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
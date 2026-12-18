import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt8
import serial
import threading
import time
import math

# ============ 行协议定义（TODO: 按你的文本协议补全） ============
# 约定：一行一帧，行尾 '\n'，ASCII 文本
# 示例（你定）：
#   ODOM,1.23,0.45,0.78,0.10,0.00,0.20\n
#   MECH_STATUS,2\n
#   FAULT,4\n
#   CMD_VEL,0.30,0.00,0.10\n
#   MECH_CMD,2\n

def pack_line(ftype, values):
    """把类型+数值拼成一行，行尾 '\n'。TODO: 按你的格式改"""
    # 例: "CMD_VEL,0.300,0.000,0.100\n"
    s = ftype + "," + ",".join(str(v) for v in values) + "\n"
    return s.encode('ascii')

def parse_line(line):
    """解析一行，返回 (ftype, [float,...]) 或 None。TODO: 按你的格式改"""
    try:
        text = line.decode('ascii').strip()
    except UnicodeDecodeError:
        return None
    if not text:
        return None
    parts = text.split(',')
    ftype = parts[0]
    try:
        values = [float(p) for p in parts[1:]]
    except ValueError:
        return None
    return ftype, values


class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 921600)
        self.declare_parameter('cmd_timeout_ms', 200)
        self.declare_parameter('read_timeout_s', 0.05)

        port = self.get_parameter('port').value
        baud = self.get_parameter('baudrate').value
        self.cmd_timeout_ms = self.get_parameter('cmd_timeout_ms').value

        self.ser = serial.Serial(
            port=port, baudrate=baud,
            timeout=self.get_parameter('read_timeout_s').value,
            write_timeout=0.05,
        )
        self.ser_lock = threading.Lock()
        self.running = True

        # 上传
        self.odom_pub  = self.create_publisher(Odometry, '/odom', 1)
        self.mech_pub  = self.create_publisher(UInt8, '/mechanism_status', 1)
        self.fault_pub = self.create_publisher(UInt8, '/fault', 1)

        # 下发
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 1)
        self.create_subscription(UInt8, '/mechanism_cmd', self.on_mech_cmd, 1)

        self.last_cmd_vel_t = 0.0
        self.cmd_vel_timeout_flag = False

        self.read_thread = threading.Thread(target=self._read_loop, daemon=True)
        self.read_thread.start()
        self.create_timer(0.1, self._check_timeout)

    # 下发
    def on_cmd_vel(self, msg):
        # TODO: 只用 linear.x, linear.y, angular.z
        line = pack_line("CMD_VEL", [msg.linear.x, msg.linear.y, msg.angular.z])
        self._send(line)
        self.last_cmd_vel_t = time.time()
        self.cmd_vel_timeout_flag = False

    def on_mech_cmd(self, msg):
        line = pack_line("MECH_CMD", [msg.data])
        self._send(line)

    def _send(self, line: bytes):
        with self.ser_lock:
            try:
                self.ser.write(line)
            except serial.SerialTimeoutException:
                self.get_logger().warn('serial write timeout, dropped')

    # 上传
    def _read_loop(self):
        while self.running and rclpy.ok():
            try:
                line = self.ser.readline()      # 阻塞至 timeout，按 '\n' 切
            except serial.SerialException:
                self.get_logger().error('serial read exception')
                # TODO: 发 /fault bit1（链路断）
                break
            if not line:
                continue                         # timeout 无数据
            parsed = parse_line(line)
            if parsed is None:
                continue                         # TODO: 可选统计坏行
            ftype, vals = parsed
            self._dispatch(ftype, vals)

    def _dispatch(self, ftype: str, vals):
        if ftype == "ODOM" and len(vals) == 6:
            x, y, yaw, vx, vy, wz = vals
            msg = Odometry()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'odom'
            msg.child_frame_id = 'base_link'
            msg.pose.pose.position.x = x
            msg.pose.pose.position.y = y
            # TODO: yaw -> quaternion z/w
            msg.twist.twist.linear.x = vx
            msg.twist.twist.linear.y = vy
            msg.twist.twist.angular.z = wz
            self.odom_pub.publish(msg)
        elif ftype == "MECH_STATUS" and len(vals) == 1:
            self.mech_pub.publish(UInt8(data=int(vals[0])))
        elif ftype == "FAULT" and len(vals) == 1:
            self.fault_pub.publish(UInt8(data=int(vals[0])))
        # else: 未知类型，丢弃

    # ---------- 超时 ----------
    def _check_timeout(self):
        if self.last_cmd_vel_t > 0 and \
           (time.time() - self.last_cmd_vel_t) * 1000 > self.cmd_timeout_ms:
            if not self.cmd_vel_timeout_flag:
                self.cmd_vel_timeout_flag = True
                self.get_logger().warn('cmd_vel timeout')
                # TODO: 停车由 MCU Safety 任务负责，这里只告警/可选发 fault

    def destroy_node(self):
        self.running = False
        if self.read_thread.is_alive():
            self.read_thread.join(timeout=1.0)
        self.ser.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
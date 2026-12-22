import math
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, UInt8
from hxc_interfaces.msg import VisionTarget

# ============ 状态 ============
STATE_INIT           = 0     # 开机准备
STATE_WAIT_START     = 1     # 等发车
STATE_GO_YELLOW      = 2     # 去黄区
STATE_SEARCH_BLOCK   = 3     # 黄区里找方块
STATE_APPROACH_BLOCK = 4     # 靠近方块
STATE_GRASP          = 5     # 抓方块
STATE_STOW_TO_TRAY   = 6     # 放托盘（搬两块才用）
STATE_PICK_FROM_TRAY = 7     # 从托盘取（搬两块才用）
STATE_GO_RAMP        = 8     # 去坡道
STATE_RAMP_ALIGN     = 9     # 坡道口对正
STATE_CLIMB          = 10    # 上坡
STATE_GO_TOWER       = 11    # 去二层塔区
STATE_STACK_ALIGN    = 12    # 对着塔区
STATE_PLACE          = 13    # 放方块
STATE_BACK_OFF       = 14    # 从塔区退出来
STATE_DECIDE         = 15    # 决定继续还是收车
STATE_GO_RAMP_DOWN   = 16    # 回坡顶
STATE_DESCEND        = 17    # 下坡
STATE_PARK           = 18    # 收车
STATE_FAULT          = 19    # 故障停下

STATE_NAME = {
    STATE_INIT: 'INIT',
    STATE_WAIT_START: 'WAIT_START',
    STATE_GO_YELLOW: 'GO_YELLOW',
    STATE_SEARCH_BLOCK: 'SEARCH_BLOCK',
    STATE_APPROACH_BLOCK: 'APPROACH_BLOCK',
    STATE_GRASP: 'GRASP',
    STATE_STOW_TO_TRAY: 'STOW_TO_TRAY',
    STATE_PICK_FROM_TRAY: 'PICK_FROM_TRAY',
    STATE_GO_RAMP: 'GO_RAMP',
    STATE_RAMP_ALIGN: 'RAMP_ALIGN',
    STATE_CLIMB: 'CLIMB',
    STATE_GO_TOWER: 'GO_TOWER',
    STATE_STACK_ALIGN: 'STACK_ALIGN',
    STATE_PLACE: 'PLACE',
    STATE_BACK_OFF: 'BACK_OFF',
    STATE_DECIDE: 'DECIDE',
    STATE_GO_RAMP_DOWN: 'GO_RAMP_DOWN',
    STATE_DESCEND: 'DESCEND',
    STATE_PARK: 'PARK',
    STATE_FAULT: 'FAULT',
}

# ============ 航点，单位 m / rad，都是发车时的坐标系 ============
# 下面是占位，场地量完把 x / y / yaw 填进来
WAYPOINTS = {
    'P_YELLOW':         (0.0, 0.0, 0.0),   # 黄区搜索点
    'P_YELLOW_EXIT':    (0.0, 0.0, 0.0),   # 黄区出口
    'P_RAMP_APPROACH':  (0.0, 0.0, 0.0),   # 坡道前
    'P_RAMP_ENTRY':     (0.0, 0.0, 0.0),   # 坡道入口
    'P_RAMP_TOP':       (0.0, 0.0, 0.0),   # 坡顶往前走一段
    'P_TOWER_MID':      (0.0, 0.0, 0.0),   # 二层中间
    'P_TOWER_APPROACH': (0.0, 0.0, 0.0),   # 塔区前
    'P_TOWER_EXIT':     (0.0, 0.0, 0.0),   # 塔区出口
    'P_RAMP_TOP_DOWN':  (0.0, 0.0, 0.0),   # 回去的坡顶
    'P_YELLOW_RETURN':  (0.0, 0.0, 0.0),   # 下坡回黄区
}

# ============ 路径，按顺序走，走完最后一点就到地方 ============
PATH_TO_YELLOW    = ['P_YELLOW']
PATH_TO_RAMP      = ['P_YELLOW_EXIT', 'P_RAMP_APPROACH', 'P_RAMP_ENTRY']
PATH_TO_TOWER     = ['P_TOWER_MID', 'P_TOWER_APPROACH']
PATH_TO_TOWER_OUT = ['P_TOWER_EXIT']
PATH_TO_RAMP_DOWN = ['P_RAMP_TOP_DOWN']
PATH_TO_RETURN    = ['P_YELLOW_RETURN']

MATCH_TIME = 240.0      # 一整局 4 分钟
PARK_MARGIN = 10.0      # 剩这么点时间就收车
TARGET_BLOCKS = 3       # 放到几块就不跑了


def clamp(val, val_min, val_max):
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
        self.subscription_start = self.create_subscription(
            Bool,
            '/start',
            self.start_callback,
            1
        )
        self.subscription_mech = self.create_subscription(
            UInt8,
            '/mechanism_status',
            self.mech_status_callback,
            1
        )
        self.subscription_fault = self.create_subscription(
            UInt8,
            '/fault',
            self.fault_callback,
            1
        )
        self.send_cmdvel = self.create_publisher(
            Twist,
            '/cmd_vel',
            1,
        )
        self.send_mech_cmd = self.create_publisher(UInt8, '/mechanism_cmd', 1)
        self.send_vision_mode = self.create_publisher(UInt8, '/vision/mode', 1)
        self.send_state = self.create_publisher(UInt8, '/mission/state', 1)

        self.timer_send_cmdvel = self.create_timer(0.02, self.Task50Hz)
        self.timer_state = self.create_timer(0.1, self.publish_state)

        self.out_speed_liner_x = 0.0
        self.out_speed_liner_y = 0.0
        self.out_speed_angular_z = 0.0

        # 视觉对正用的目标位置（相对车头）
        self.target_line_x = 0.0
        self.target_line_y = 0.0
        self.target_yaw = 0.0

        self.kpX = 0.1
        self.kpY = 0.1
        self.kpWZ = 0.1

        self.vmax = 0.3          # 走航点的最大速度 m/s
        self.wmax = 0.5          # 最大转速度 rad/s
        self.dist_tol = 0.03     # 走航点算到位的距离 m
        self.yaw_tol = 0.05      # 走航点算到位的角度 rad

        self.grab_dist = 0.2     # 抓方块时方块要离车头多远 m
        self.stack_dist = 0.25   # 放方块时塔区要离车头多远 m

        # 自己现在在哪，从 /odom 来
        self.pose = (0.0, 0.0, 0.0)
        self.odom_ok = False

        # 状态机
        self.state = STATE_INIT
        self.start_flag = False
        self.start_t = 0.0        # 发车时间
        self.path_idx = 0         # 走到路径的第几个点了
        self.blocks_placed = 0    # 已经放了几块
        self.carry_two = False    # 一次搬两块，先不开

        self.vision_found_cnt = 0      # 连续找到计数
        self.vision_lost_t = 0.0       # 丢目标计时（这一版还没用上）
        self.grasp_t0 = 0.0            # GRASP 开始时间
        self.grasp_sent = False        # 是否已发指令
        self.mech_sent = False         # 机构指令发出去还没完
        self.home_sent = False
        self.mech_state = 0            # 来自 /mechanism_status
        self.fault_mask = 0            # 来自 /fault
        self.last_vision_msg = VisionTarget()
        self.fault_reason = ''

    # ============ 50Hz 主循环 ============
    def Task50Hz(self):
        self.tick_state()
        self.call_send_cmd_vel()

    def tick_state(self):
        if self.fault_mask != 0:
            self.enter_fault('下位机报故障 ' + str(self.fault_mask))
        elif self.state == STATE_INIT:
            self.state_init()
        elif self.state == STATE_WAIT_START:
            self.state_wait_start()
        elif self.state == STATE_GO_YELLOW:
            self.state_go_yellow()
        elif self.state == STATE_SEARCH_BLOCK:
            self.state_search_block()
        elif self.state == STATE_APPROACH_BLOCK:
            self.state_approach_block()
        elif self.state == STATE_GRASP:
            self.state_grasp()
        elif self.state == STATE_STOW_TO_TRAY:
            self.state_stow_to_tray()
        elif self.state == STATE_PICK_FROM_TRAY:
            self.state_pick_from_tray()
        elif self.state == STATE_GO_RAMP:
            self.state_go_ramp()
        elif self.state == STATE_RAMP_ALIGN:
            self.state_ramp_align()
        elif self.state == STATE_CLIMB:
            self.state_climb()
        elif self.state == STATE_GO_TOWER:
            self.state_go_tower()
        elif self.state == STATE_STACK_ALIGN:
            self.state_stack_align()
        elif self.state == STATE_PLACE:
            self.state_place()
        elif self.state == STATE_BACK_OFF:
            self.state_back_off()
        elif self.state == STATE_DECIDE:
            self.state_decide()
        elif self.state == STATE_GO_RAMP_DOWN:
            self.state_go_ramp_down()
        elif self.state == STATE_DESCEND:
            self.state_descend()
        elif self.state == STATE_PARK:
            self.stop()
        elif self.state == STATE_FAULT:
            self.stop()

    def set_state(self, new_state):
        if new_state == self.state:
            return
        self.get_logger().info(
            STATE_NAME[self.state] + ' -> ' + STATE_NAME[new_state]
        )
        self.state = new_state
        if new_state == STATE_SEARCH_BLOCK:
            self.send_vision_mode.publish(UInt8(data=0))
        elif new_state == STATE_APPROACH_BLOCK:
            self.send_vision_mode.publish(UInt8(data=1))
        elif new_state == STATE_STACK_ALIGN:
            self.send_vision_mode.publish(UInt8(data=2))

    def enter_fault(self, reason):
        self.stop()
        self.fault_reason = reason
        self.get_logger().error('停车进 FAULT: ' + reason)
        self.set_state(STATE_FAULT)

    # ============ 各个状态 ============
    def state_init(self):
        # 等 odom 上来，发一次 HOME，然后等发车
        if not self.odom_ok:
            return
        if not self.home_sent:
            self.send_mech_cmd.publish(UInt8(data=1))   # HOME
            self.home_sent = True
            return
        self.set_state(STATE_WAIT_START)

    def state_wait_start(self):
        # 停着等 /start
        self.stop()
        if self.start_flag:
            self.start_t = time.time()
            self.set_state(STATE_GO_YELLOW)

    def state_go_yellow(self):
        # 走航点到黄区搜索点
        if self.walk_path(PATH_TO_YELLOW):
            self.stop()
            self.set_state(STATE_SEARCH_BLOCK)

    def state_search_block(self):
        # 原地慢慢转着找，连着看到 5 帧就算找到了
        self.slow_turn()
        if self.vision_found_cnt >= 5:
            self.stop()
            self.vision_found_cnt = 0
            self.set_state(STATE_APPROACH_BLOCK)

    def state_approach_block(self):
        # 跟着方块走，把它对到车头正前方的抓取距离
        if not self.last_vision_msg.found:
            self.stop()
            self.set_state(STATE_SEARCH_BLOCK)
            return
        self.target_line_x = self.grab_dist
        self.target_line_y = 0.0
        self.target_yaw = 0.0
        self.calculate_speed()
        if self.is_aligned():
            self.stop()
            self.set_state(STATE_GRASP)

    def state_grasp(self):
        # 停车发抓取指令，等机构报完成
        r = self.mech_done(2)   # GRAB_AND_LIFT
        if r == 'done':
            if self.carry_two:
                self.set_state(STATE_STOW_TO_TRAY)
            else:
                self.set_state(STATE_GO_RAMP)
        elif r == 'fail':
            self.enter_fault('抓取失败')

    def state_stow_to_tray(self):
        # 把手里的方块放到车上托盘，再去抓第二块
        r = self.mech_done(5)   # STOW_TO_TRAY
        if r == 'done':
            self.set_state(STATE_SEARCH_BLOCK)
        elif r == 'fail':
            self.enter_fault('放托盘失败')

    def state_pick_from_tray(self):
        # 在塔区从托盘取第二块
        r = self.mech_done(6)   # PICK_FROM_TRAY
        if r == 'done':
            self.set_state(STATE_STACK_ALIGN)
        elif r == 'fail':
            self.set_state(STATE_BACK_OFF)

    def state_go_ramp(self):
        # 走路径到坡道入口
        if self.walk_path(PATH_TO_RAMP):
            self.stop()
            self.set_state(STATE_RAMP_ALIGN)

    def state_ramp_align(self):
        # 在坡道口低速再对一次正
        if self.walk_to('P_RAMP_ENTRY', 0.1):
            self.stop()
            self.set_state(STATE_CLIMB)

    def state_climb(self):
        # 上坡，慢慢直着走上去
        if self.walk_to('P_RAMP_TOP', 0.15):
            self.set_state(STATE_GO_TOWER)

    def state_go_tower(self):
        # 从坡顶走到塔区前
        if self.walk_path(PATH_TO_TOWER):
            self.stop()
            self.set_state(STATE_STACK_ALIGN)

    def state_stack_align(self):
        # 对着塔区，对到能放的位置；看不到就先停着等
        if not self.last_vision_msg.found:
            self.stop()
            return
        self.target_line_x = self.stack_dist
        self.target_line_y = 0.0
        self.target_yaw = 0.0
        self.calculate_speed()
        if self.is_aligned():
            self.stop()
            self.set_state(STATE_PLACE)

    def state_place(self):
        # 放到空槽里，等机构报完成
        r = self.mech_done(3)   # PLACE_SLOT
        if r == 'done':
            self.blocks_placed += 1
            if self.carry_two:
                self.set_state(STATE_PICK_FROM_TRAY)
            else:
                self.set_state(STATE_BACK_OFF)
        elif r == 'fail':
            self.set_state(STATE_BACK_OFF)

    def state_back_off(self):
        # 从塔区退出来
        if self.walk_path(PATH_TO_TOWER_OUT):
            self.set_state(STATE_DECIDE)

    def state_decide(self):
        # 时间还够、块还没放够就再跑一趟，不然收车
        if self.time_left() < PARK_MARGIN:
            self.set_state(STATE_PARK)
        elif self.blocks_placed >= TARGET_BLOCKS:
            self.set_state(STATE_PARK)
        else:
            self.set_state(STATE_GO_RAMP_DOWN)

    def state_go_ramp_down(self):
        # 走回坡顶
        if self.walk_path(PATH_TO_RAMP_DOWN):
            self.stop()
            self.set_state(STATE_DESCEND)

    def state_descend(self):
        # 下坡，慢慢走回黄区那边
        if self.walk_path(PATH_TO_RETURN):
            self.stop()
            self.set_state(STATE_GO_YELLOW)

    # ============ 走航点 ============
    def walk_to(self, name, max_speed=None):
        # 走到航点 name，到了返回 True。
        # 做法：算出航点在车头方向差多少、左边差多少，按比例给速度
        tx, ty, tyaw = WAYPOINTS[name]
        x, y, yaw = self.pose
        dx = tx - x
        dy = ty - y
        c = math.cos(yaw)
        s = math.sin(yaw)
        ex = c * dx + s * dy        # 车头方向还差多少
        ey = -s * dx + c * dy       # 左边方向还差多少
        eyaw = math.atan2(math.sin(tyaw - yaw), math.cos(tyaw - yaw))
        vmax = self.vmax if max_speed is None else max_speed
        self.out_speed_liner_x = clamp(self.kpX * ex, -vmax, vmax)
        self.out_speed_liner_y = clamp(self.kpY * ey, -vmax, vmax)
        self.out_speed_angular_z = clamp(self.kpWZ * eyaw, -self.wmax, self.wmax)
        return math.hypot(dx, dy) < self.dist_tol and abs(eyaw) < self.yaw_tol

    def walk_path(self, path):
        # 按顺序走一串航点，全部走完返回 True
        if self.walk_to(path[self.path_idx]):
            self.path_idx += 1
            if self.path_idx >= len(path):
                self.path_idx = 0
                return True
        return False

    def send_mech(self, cmd):
        # 发一条机构指令，顺便把上一次的状态清掉，免得马上被当成做完
        self.stop()
        self.mech_state = 0
        self.send_mech_cmd.publish(UInt8(data=cmd))

    def mech_done(self, cmd):
        # 发机构指令并等 /mechanism_status 报完成
        # 返回 'doing' 还在做 / 'done' 做完了 / 'fail' 失败了
        if not self.mech_sent:
            self.send_mech(cmd)
            self.mech_sent = True
            return 'doing'
        if self.mech_state == 2:
            self.mech_sent = False
            return 'done'
        if self.mech_state == 3:
            self.mech_sent = False
            return 'fail'
        return 'doing'

    def call_send_cmd_vel(self):
        msg = Twist()
        msg.linear.x = self.out_speed_liner_x
        msg.linear.y = self.out_speed_liner_y
        msg.angular.z = self.out_speed_angular_z  # rad/s
        self.send_cmdvel.publish(msg)

    def stop(self):
        self.out_speed_liner_x = 0.0
        self.out_speed_liner_y = 0.0
        self.out_speed_angular_z = 0.0

    def slow_turn(self):
        self.out_speed_liner_x = 0.0
        self.out_speed_liner_y = 0.0
        self.out_speed_angular_z = 0.3

    def is_aligned(self):
        if abs(self.target_line_x - self.last_vision_msg.x) < 0.01 and \
           abs(self.target_line_y - self.last_vision_msg.y) < 0.01 and \
           abs(self.target_yaw - self.last_vision_msg.yaw) < 0.01:
            return True
        return False

    def calculate_speed(self):
        xError = self.target_line_x - self.last_vision_msg.x
        yError = self.target_line_y - self.last_vision_msg.y
        wzError = self.target_yaw - self.last_vision_msg.yaw
        self.out_speed_liner_x = clamp(self.kpX * xError, -1, 1)
        self.out_speed_liner_y = clamp(self.kpY * yError, -1, 1)
        self.out_speed_angular_z = clamp(self.kpWZ * wzError, -1, 1)

    # ============ 收消息 ============
    def vision_callback(self, msg):
        self.last_vision_msg = msg
        if msg.found:
            self.vision_found_cnt += 1
        else:
            self.vision_found_cnt = 0

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)
        self.odom_ok = True

    def start_callback(self, msg):
        self.start_flag = bool(msg.data)

    def mech_status_callback(self, msg):
        self.mech_state = int(msg.data)

    def fault_callback(self, msg):
        self.fault_mask = int(msg.data)

    # ============ 小工具 ============
    def time_left(self):
        if self.start_t == 0.0:
            return MATCH_TIME
        return MATCH_TIME - (time.time() - self.start_t)

    def publish_state(self):
        self.send_state.publish(UInt8(data=int(self.state)))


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

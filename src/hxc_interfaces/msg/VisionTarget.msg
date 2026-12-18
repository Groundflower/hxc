std_msgs/Header header
bool found

uint8 color        # 0 未知，1 红，2 蓝

float32 x          # 底盘系前方，m
float32 y          # 底盘系左向，m
float32 yaw        # 目标朝向偏差，rad

float32 conf

uint8 mode         # 0 搜索，1 接近，2 堆塔
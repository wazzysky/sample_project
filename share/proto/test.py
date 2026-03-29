import socket
import time
import zss_cmd_pb2       # 导入刚才生成的协议
import zss_cmd_type_pb2

# ================= 配置区 =================
# TODO: 把这里改成你刚才在串口监视器里看到的 ESP32 IP 地址！
ESP32_IP = "255.255.255.255" 
CMD_PORT = 10086
STATUS_PORT = 10087
# ==========================================

# 1. 创建发送套接字 (给小车发指令)
sock_send = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock_send.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

# 2. 创建接收套接字 (听小车的回传)
sock_recv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock_recv.bind(("0.0.0.0", STATUS_PORT))
sock_recv.settimeout(0.05) # 非阻塞接收，等不到就跳过

def send_test_cmd():
    # 构造一条机器人控制指令
    cmd = zss_cmd_pb2.Robot_Command()
    cmd.robot_id = 1
    
    # 模拟开启吸球电机
    cmd.dribble_spin = 50 
    
    # 模拟平射踢球，放电时间 2000us
    cmd.kick_mode = zss_cmd_pb2.Robot_Command.KICK
    cmd.kick_discharge_time = 2000 
    
    # 模拟速度下发：Vx = 1.5m/s (协议里放大了1000倍)
    cmd.cmd_vel.velocity_x = 1500  
    cmd.cmd_vel.velocity_y = 0
    cmd.cmd_vel.use_imu = False
    cmd.cmd_vel.velocity_r = 500   # 自旋角速度 0.5rad/s
    
    # 序列化为二进制并发送！
    data = cmd.SerializeToString()
    sock_send.sendto(data, (ESP32_IP, CMD_PORT))
    print(f"🚀 发送控制包 -> Vx: 1.5m/s, 踢球模式: KICK")

def recv_status():
    try:
        # 尝试接收小车发回来的状态包
        data, addr = sock_recv.recvfrom(1024)
        status = zss_cmd_pb2.Robot_Status()
        status.ParseFromString(data) # 反序列化
        print(f"   ✅ 收到小车 {status.robot_id} 回传! 电池: {status.battery/100.0}V, 电容: {status.capacitance/100.0}V, Odom_X: {status.odom.poses[0].x:.2f}")
    except socket.timeout:
        # 没收到也不管，继续下一个循环
        pass

if __name__ == "__main__":
    print(f"开始向 ESP32 ({ESP32_IP}) 发起双向通讯测试...")
    try:
        while True:
            send_test_cmd()
            recv_status()
            time.sleep(0.1)  # 以 10Hz 的频率测试发包
    except KeyboardInterrupt:
        print("\n测试结束。")
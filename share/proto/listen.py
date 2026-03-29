import socket
import zss_cmd_pb2  # 确保这个名字和你的 pb2 文件一致

# 监听局域网内所有的 10087 端口
sock_recv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock_recv.bind(("0.0.0.0", 10087))

print("🎧 正在监听轻量级心跳包 (Multicast_Status)...")

while True:
    data, addr = sock_recv.recvfrom(1024)
    
    try:
        # 尝试按照 Multicast_Status 来解包
        status = zss_cmd_pb2.Multicast_Status()
        status.ParseFromString(data)
        
        # 如果能成功解析并且有 ID，说明包格式完美！
        if status.robot_id != 0:
            print(f"[{addr[0]}] 收到心跳! ID: {status.robot_id}, 电池: {status.battery}, 电容: {status.capacitance}")
            
    except Exception as e:
        # 如果解包失败（比如收到了重型单播包），就跳过
        pass
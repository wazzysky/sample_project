#include "robot_esp32.h"
#include "esp_log.h"
#include <math.h>

static const char *TAG = "ROBOT_CORE";

RobotESP32::RobotESP32() {
    ESP_LOGI(TAG, "🤖 机器人核心控制层初始化完成");
    
    // 替代原先的 yaml 文件读取，直接写入默认 PID 参数
    device.set_angle_pid(1.5f, 0.0f, 0.1f); 

    // ---------------------------------------------------------
    // ★ 预计算非对称矩阵的伪逆系数 (Pseudo-inverse Constants)
    // 这样在 100Hz 的控制循环中就完全不需要算 sin/cos 和除法了
    // ---------------------------------------------------------
    float sinF = sin(ANGLE_FRONT);
    float sinB = sin(ANGLE_BACK);
    float cosF = cos(ANGLE_FRONT);
    float cosB = cos(ANGLE_BACK);

    k_x       = WHEEL_RADIUS / (2.0f * (cosF + cosB));
    k_y_front = WHEEL_RADIUS / (4.0f * sinF);
    k_y_back  = WHEEL_RADIUS / (4.0f * sinB);
    k_w_front = (WHEEL_RADIUS * cosB) / (2.0f * ROBOT_RADIUS * (cosF + cosB));
    k_w_back  = (WHEEL_RADIUS * cosF) / (2.0f * ROBOT_RADIUS * (cosF + cosB));
}

RobotESP32::~RobotESP32() {}

void RobotESP32::set_command(const ZSS_New_Robot_Command& cmd) {
    // 1. 设置速度 (注意协议里的单位转换：上位机发来的是毫米/秒，我们要转成米/秒)
    float vx = cmd.cmd_vel.velocity_x / 1000.0f;
    float vy = cmd.cmd_vel.velocity_y / 1000.0f;
    
    // 如果上位机指定了 use_imu 为 true，vw 就是目标朝向角，否则就是自旋角速度
    float vw = 0.0f;
    if (cmd.cmd_vel.use_imu) {
        // 这里需要做一个简易的 P 控制器：目标角度 - 当前角度
        float angle_error = (cmd.cmd_vel.imu_theta / 1000.0f) - device.imu_status.theta_z;
        vw = angle_error * 2.0f; // 这里的 2.0f 是 P 参数，可微调
    } else {
        vw = cmd.cmd_vel.velocity_r / 1000.0f;
    }
    
    // 把底盘的整体目标速度丢给 STM32，让它自己去算逆解和控制电机
    device.set_vel(vx, vy, vw);

    // 2. 设置吸球电机
    device.set_dribbler(cmd.dribble_spin);

    // 3. 击球控制触发
    if (cmd.kick_mode != ZSS_New_Robot_Command_KickMode_NONE) {
        device.shoot_chip(
            cmd.kick_mode == ZSS_New_Robot_Command_KickMode_CHIP ? 1 : 0, 
            cmd.kick_discharge_time
        );
    }
}

void RobotESP32::update() {
    // 1. 触发一次 SPI 全双工传输，发命令的同时，把 STM32 测到的真实数据读回来
    device.read_write_stm32();

    // 2. 读取 STM32 传上来的车轮【真实测速】 (编码器反馈)
    std::array<float, 4> current_wheels;
    for(int i = 0; i < 4; i++) {
        current_wheels[i] = device.wheel[i].load();
    }

    // 3. 运动学正解：根据真实轮速，反推出此时底盘的实际物理速度
    float real_vx = 0, real_vy = 0, real_vw = 0;
    forward_kinematics(current_wheels, real_vx, real_vy, real_vw);

    // 4. 纯物理里程计推算 (Dead Reckoning)
    float dt = 0.01f; // 控制任务的周期设为 10ms (100Hz)
    
    // 航向角优先信任 IMU 数据 (因为轮子打滑会导致角度积分漂移极大)
    if (device.have_imu.load()) {
        pose_w += device.imu_status.omega_z * dt; 
    } else {
        pose_w += real_vw * dt;
    }
    
    // 将车体坐标系下的速度，旋转转换到全局坐标系
    float sin_w = sin(pose_w);
    float cos_w = cos(pose_w);
    float global_vx = real_vx * cos_w - real_vy * sin_w;
    float global_vy = real_vx * sin_w + real_vy * cos_w;

    // 积分得出全局坐标！这就是你回传给上位机的真实位姿！
    pose_x += global_vx * dt;
    pose_y += global_vy * dt;
}

// ---------------------------------------------------------
// 高效运动学正解 (适配任意前/后非对称安装角度)
// 这里只剩下极致压缩的乘法和加法，完美压榨 ESP32 算力
// ---------------------------------------------------------
void RobotESP32::forward_kinematics(const std::array<float, 4>& w, float& vx, float& vy, float& vw) {
    vx = (-w[0] - w[1] + w[2] + w[3]) * k_x;
    vy = ( w[0] - w[1]) * k_y_front + (w[3] - w[2]) * k_y_back;
    vw = ( w[0] + w[1]) * k_w_front + (w[2] + w[3]) * k_w_back;
}
#pragma once
#include "device_esp32.h"
#include "zss_cmd.pb.h"
#include <array>

class RobotESP32 {
public:
    DeviceESP32 device;
    // 机器人当前里程计位姿 (全局坐标系)
    float pose_x = 0;
    float pose_y = 0;
    float pose_w = 0;

    RobotESP32();
    ~RobotESP32();

    void set_command(const ZSS_New_Robot_Command& cmd);
    void update();

private:
    // ---------------------------------------------------------
    // 底盘机械参数设置区
    // ---------------------------------------------------------
    static constexpr float WHEEL_RADIUS = 0.025f; // 车轮半径 (米)
    static constexpr float ROBOT_RADIUS = 0.090f; // 轮子到车体中心的距离 (米)
    
    // ★ 替换为你真实小车的安装角度 (弧度制)
    // 假设你们的车是前轮夹角较小(比如30°/0.5236rad)，后轮较大(比如45°/0.7854rad)
    // 如果是标准的 45° 完美对称车，就把这两个都改成 0.785398f 即可
    static constexpr float ANGLE_FRONT = 0.785398f; 
    static constexpr float ANGLE_BACK  = 0.785398f; 

    // ---------------------------------------------------------
    // 运动学正解预计算系数 (运行时零三角函数开销，直接乘加)
    // ---------------------------------------------------------
    float k_x;
    float k_y_front;
    float k_y_back;
    float k_w_front;
    float k_w_back;

    // 运动学正解函数：只保留正解，将 STM32 传回的轮速转化为底盘真实速度
    void forward_kinematics(const std::array<float, 4>& wheel_speeds, float& vx, float& vy, float& vw);
};
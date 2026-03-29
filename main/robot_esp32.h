#pragma once
#include "device_esp32.h"
#include "zss_cmd.pb.h"
#include <array>

class RobotESP32 {
public:
    DeviceESP32 device;

    float pose_x = 0;
    float pose_y = 0;
    float pose_w = 0;

    RobotESP32();
    ~RobotESP32();

    void set_command(const ZSS_New_Robot_Command& cmd);
    void update();

private:

    static constexpr float WHEEL_RADIUS = 0.025f; // 车轮半径 (米)
    static constexpr float ROBOT_RADIUS = 0.090f; // 轮子到车体中心的距离 (米)
    
    // 45° 
    static constexpr float ANGLE_FRONT = 0.785398f; 
    static constexpr float ANGLE_BACK  = 0.785398f; 

    float k_x;
    float k_y_front;
    float k_y_back;
    float k_w_front;
    float k_w_back;

    void forward_kinematics(const std::array<float, 4>& wheel_speeds, float& vx, float& vy, float& vw);
};
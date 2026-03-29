#include "robot_esp32.h"
#include "esp_log.h"
#include <math.h>

static const char *TAG = "ROBOT_CORE";

RobotESP32::RobotESP32() {
    ESP_LOGI(TAG, "🤖 机器人核心控制层初始化完成");
    
    device.set_angle_pid(1.5f, 0.0f, 0.1f); 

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
    float vx = cmd.cmd_vel.velocity_x / 1000.0f;
    float vy = cmd.cmd_vel.velocity_y / 1000.0f;

    float vw = 0.0f;
    if (cmd.cmd_vel.use_imu) {

        float angle_error = (cmd.cmd_vel.imu_theta / 1000.0f) - device.imu_status.theta_z;
        vw = angle_error * 2.0f; // 这里的 2.0f 是 P 参数，可微调
    } else {
        vw = cmd.cmd_vel.velocity_r / 1000.0f;
    }
    
    device.set_vel(vx, vy, vw);

    device.set_dribbler(cmd.dribble_spin);

    if (cmd.kick_mode != ZSS_New_Robot_Command_KickMode_NONE) {
        device.shoot_chip(
            cmd.kick_mode == ZSS_New_Robot_Command_KickMode_CHIP ? 1 : 0, 
            cmd.kick_discharge_time
        );
    }
}

void RobotESP32::update() {
    device.read_write_stm32();

    std::array<float, 4> current_wheels;
    for(int i = 0; i < 4; i++) {
        current_wheels[i] = device.wheel[i].load();
    }

    float real_vx = 0, real_vy = 0, real_vw = 0;
    forward_kinematics(current_wheels, real_vx, real_vy, real_vw);

    float dt = 0.01f; 
    
    if (device.have_imu.load()) {
        pose_w += device.imu_status.omega_z * dt; 
    } else {
        pose_w += real_vw * dt;
    }
    
    float sin_w = sin(pose_w);
    float cos_w = cos(pose_w);
    float global_vx = real_vx * cos_w - real_vy * sin_w;
    float global_vy = real_vx * sin_w + real_vy * cos_w;

    pose_x += global_vx * dt;
    pose_y += global_vy * dt;
}

void RobotESP32::forward_kinematics(const std::array<float, 4>& w, float& vx, float& vy, float& vw) {
    vx = (-w[0] - w[1] + w[2] + w[3]) * k_x;
    vy = ( w[0] - w[1]) * k_y_front + (w[3] - w[2]) * k_y_back;
    vw = ( w[0] + w[1]) * k_w_front + (w[2] + w[3]) * k_w_back;
}
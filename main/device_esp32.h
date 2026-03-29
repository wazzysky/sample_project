#pragma once

#include <stdio.h>
#include <stdint.h>
#include <atomic>
#include <mutex>
#include <array>
#include "driver/gpio.h"
#include "driver/spi_master.h"

// 替换掉原先的 pigpio 宏，使用 ESP32 的引脚枚举
#define GPIO_SHOOT (GPIO_NUM_23) 
#define GPIO_CHIP  (GPIO_NUM_24)

#define SHOOT_MODE 0
#define CHIP_MODE 1

const uint8_t stm32TxFrameHeader = 0xbb;
const int spi_length = 32;

class DeviceESP32 {
public:
    DeviceESP32();
    ~DeviceESP32();

    // 核心：SPI 读写任务
    void read_write_stm32();

    void set_dribbler(int dribble_val) { drib_power = dribble_val; };

    void set_vel(float vel_x, float vel_y, float vel_w) {
        vel_all[0] = vel_x; vel_all[1] = vel_y; vel_all[2] = vel_w;
    };

    std::array<std::atomic<float>, 4> wheel = {0};

    void set_angle_pid(float kp, float ki, float kd) {
        angle_pid[0] = kp; angle_pid[1] = ki; angle_pid[2] = kd;
    };
    struct imu_data {
        float acc_x, acc_y, acc_z;
        float omega_x, omega_y, omega_z;
        float theta_x, theta_y, theta_z;
    } imu_status;

    std::mutex imu_mutex;
    std::atomic<bool> have_imu;
    std::atomic<bool> use_imu;

    std::atomic<int> have_infrare;
    std::atomic<float> battery_vol;
    std::atomic<float> cap_vol;
    std::array<std::atomic<float>, 3> angle_pid = {0};

    // 击球控制
    float shoot_chip(bool kick_mode, float kick_discharge_time);

private:
    std::array<std::atomic<float>, 3> vel_all = {0};
    std::atomic<int> drib_power;

    spi_device_handle_t spi_handle;
    
    uint8_t tx_data_spi[spi_length];
    uint8_t rx_data_spi[spi_length];

#pragma pack(push, 1)
    struct CM4_to_stm32_spi {
        uint8_t drib_power;
        int16_t vel[3];
        int16_t angle_pid[3];
        int16_t wheel_pid[3];
        bool use_imu;
    };

    struct stm32_to_CM4_spi {
        int16_t imu_data[9];
        bool infrare_flag;
        bool getBall;
        bool imu_online;
        int8_t battery_vol;
        int16_t cap_vol;
        int16_t wheel[4];
    };
#pragma pack(pop)
};
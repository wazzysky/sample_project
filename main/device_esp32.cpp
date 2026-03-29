#include "device_esp32.h"
#include "esp_log.h"
#include "esp_rom_sys.h" 
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "DEVICE_HW";

// 定义与 STM32 通讯的 SPI 引脚 (请根据你的实际飞线情况修改)
#define PIN_NUM_MISO 2
#define PIN_NUM_MOSI 7
#define PIN_NUM_CLK  6
#define PIN_NUM_CS   8

DeviceESP32::DeviceESP32() {
    ESP_LOGI(TAG, "初始化底层硬件外设...");

    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = (1ULL << GPIO_SHOOT) | (1ULL << GPIO_CHIP);
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);

    gpio_set_level(GPIO_SHOOT, 0);
    gpio_set_level(GPIO_CHIP, 0);

    //初始化 SPI 总线
    spi_bus_config_t buscfg = {};
    buscfg.mosi_io_num = PIN_NUM_MOSI;
    buscfg.miso_io_num = PIN_NUM_MISO;
    buscfg.sclk_io_num = PIN_NUM_CLK;
    buscfg.quadwp_io_num = -1;
    buscfg.quadhd_io_num = -1;
    buscfg.max_transfer_sz = spi_length + 8;
    
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));

    //将 STM32 作为从机挂载到 SPI 总线
    spi_device_interface_config_t devcfg = {}; 
    devcfg.mode = 0;                              
    devcfg.clock_speed_hz = 10 * 1000 * 1000;     
    devcfg.spics_io_num = PIN_NUM_CS;             
    devcfg.queue_size = 7;                        
    
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &devcfg, &spi_handle));

    have_imu = true; // 假设初始在线，具体由 STM32 返回包决定
    ESP_LOGI(TAG, "SPI DMA 初始化完成！时钟: 10MHz");
}

DeviceESP32::~DeviceESP32() {
    spi_bus_remove_device(spi_handle);
    spi_bus_free(SPI2_HOST);
}

void DeviceESP32::read_write_stm32() {
    CM4_to_stm32_spi tx = {};
    stm32_to_CM4_spi rx = {};

    // 打包发送给 STM32 的数据
    tx.drib_power = drib_power.load();
    tx.use_imu = use_imu.load();

    for(int i = 0; i < 3; i++) {
        // 与你原来的逻辑一致，w轴(索引2)乘100，xy轴乘1000
        if(i == 2) {
            tx.vel[i] = (int16_t)(vel_all[i].load() * 100);
        } else {
            tx.vel[i] = (int16_t)(vel_all[i].load() * 1000);
        }
        tx.angle_pid[i] = (int16_t)(angle_pid[i].load() * 1000);
    }

    memcpy(tx_data_spi, &tx, sizeof(tx));

    // 配置并执行 SPI 全双工传输
    spi_transaction_t t = {};
    t.length = spi_length * 8;
    t.tx_buffer = tx_data_spi;
    t.rx_buffer = rx_data_spi; 

    // 阻塞式传输 (因为使用了 DMA 且时钟高达10MHz，32字节传输仅需约 30 微秒)
    esp_err_t ret = spi_device_transmit(spi_handle, &t); 

    if (ret == ESP_OK) {
        // 3. 解包 STM32 返回的数据
        memcpy(&rx, rx_data_spi, sizeof(rx));

        have_imu.store(rx.imu_online);
        
        {
            std::scoped_lock lock(imu_mutex);
            imu_status.acc_x = rx.imu_data[0] / 100.0f;
            imu_status.acc_y = rx.imu_data[1] / 100.0f;
            imu_status.acc_z = rx.imu_data[2] / 100.0f;
            imu_status.omega_x = rx.imu_data[3] / 100.0f;
            imu_status.omega_y = rx.imu_data[4] / 100.0f;
            imu_status.omega_z = rx.imu_data[5] / 100.0f;
            imu_status.theta_x = rx.imu_data[6] / 100.0f;
            imu_status.theta_y = rx.imu_data[7] / 100.0f;
            imu_status.theta_z = rx.imu_data[8] / 100.0f;
        }

        have_infrare.store(rx.infrare_flag);
        battery_vol.store(rx.battery_vol / 5.0f);
        cap_vol.store(rx.cap_vol / 100.0f);

        for(int i = 0; i < 4; i++) {
            wheel[i].store(rx.wheel[i] / 10.0f);
        }
    }
}

float DeviceESP32::shoot_chip(bool kick_mode, float kick_discharge_time) {
    int kick_flag = -1;
    gpio_num_t kick_gpio;

    if (kick_mode == SHOOT_MODE) {
        kick_gpio = GPIO_SHOOT;
    } else if (kick_mode == CHIP_MODE) {
        kick_gpio = GPIO_CHIP;
    } else {
        ESP_LOGE(TAG, "错误的踢球模式！");
        return -1;
    }

    if (kick_discharge_time > 0) {
        // 激活动力引脚
        gpio_set_level(kick_gpio, 1);
        
        // 【关键点】在 Linux 下你使用的是 std::this_thread::sleep_for(microseconds)
        // 在 FreeRTOS 中，vTaskDelay 的最小单位是 1ms (甚至 10ms，取决于配置)
        // RoboCup 踢球的放电时间通常极短（几千微秒以内），所以必须使用底层的 ROM 延时！
        // 这种延时虽然会占用 CPU 几个毫秒，但能保证放电时间的极致精确。
        esp_rom_delay_us((uint32_t)kick_discharge_time); 
        
        // 关闭动力引脚
        gpio_set_level(kick_gpio, 0);

        ESP_LOGI(TAG, "💥 击发完成! 模式: %d, 放电时间: %d us, 当前电容: %.1fV", 
                 kick_mode, (int)kick_discharge_time, cap_vol.load());
                 
        kick_flag = kick_mode;
    }
    return kick_flag;
}
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "robot_esp32.h"
#include <atomic>

// 引入 Nanopb 解析库和生成的协议头文件
#include <pb_encode.h>
#include <pb_decode.h>
#include "zss_cmd.pb.h"
#include "vision_detection.pb.h"

static const char *TAG = "ROBOCUP_CORE";

// TODO: 修改为你的实验室 WiFi 和 端口
#define WIFI_SSID      "ZJUNlict_GS7_5G"
#define WIFI_PASS      "zjunlictsudo"

#define CMD_PORT              14234             // 对应 receive_port
#define STATUS_SINGLE_PORT    14134             // 对应 send_single_port
#define STATUS_MULTICAST_PORT 13134             // 对应 send_multicast_port
#define MULTICAST_IP          "225.225.225.225" // 对应 multicast_addr

#define ROBOT_ID               7

std::atomic<uint32_t> active_target_ip{0xFFFFFFFF}; // 全局目标 IP

QueueHandle_t cmd_queue;
RobotESP32 my_robot;

// 2. 机器人控制任务 (替代原先的 cmd_callback)
void robot_control_task(void *pvParameters) {
    ZSS_New_Robot_Command cmd; 

    ESP_LOGI(TAG, "🚀 机器人控制任务启动，开始 100Hz 高频循环");

    // 记录上一次任务唤醒的时间，用于实现极其精准的 10ms (100Hz) 控制周期
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); 

    while (1) {
        if (xQueueReceive(cmd_queue, &cmd, 0) == pdTRUE) {  //非阻塞
            my_robot.set_command(cmd);
        }

        my_robot.update();                                  //核心状态机和运动学解算

        vTaskDelayUntil(&xLastWakeTime, xFrequency);        //绝对休眠
    }
}

void udp_cmd_receive_task(void *pvParameters) {
    uint8_t rx_buffer[1024];
    struct sockaddr_in dest_addr;
    int print_counter = 0; // ★ 新增：打印计数器

    while (1) {
        dest_addr.sin_addr.s_addr = htonl(INADDR_ANY);
        dest_addr.sin_family = AF_INET;
        dest_addr.sin_port = htons(CMD_PORT);

        int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
        if (sock < 0) {
            ESP_LOGE(TAG, "创建 Socket 失败: errno %d", errno);
            vTaskDelay(1000 / portTICK_PERIOD_MS);
            continue;
        }

        bind(sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
        ESP_LOGI(TAG, "✅ UDP 监听开启，等待上位机指令，端口: %d", CMD_PORT);

        while (1) {
            struct sockaddr_storage source_addr;
            socklen_t socklen = sizeof(source_addr);
            
            // 阻塞接收 UDP 数据包
            int len = recvfrom(sock, rx_buffer, sizeof(rx_buffer), 0, (struct sockaddr *)&source_addr, &socklen);

            if (len > 0) {
                struct sockaddr_in *sender = (struct sockaddr_in *)&source_addr;
                uint32_t sender_ip = sender->sin_addr.s_addr;

                if (active_target_ip.load() != sender_ip) {
                    active_target_ip.store(sender_ip);
                    ESP_LOGI(TAG, "🔗 捕获到上位机！IP: %s，回传模式切换为单播", inet_ntoa(sender->sin_addr));
                }

                ZSS_New_Robot_Command cmd_msg = ZSS_New_Robot_Command_init_zero;
                pb_istream_t stream = pb_istream_from_buffer(rx_buffer, len);
                bool status = pb_decode(&stream, ZSS_New_Robot_Command_fields, &cmd_msg);
                
                if (status) {
                    // ★ 降频全量打印：每收到 30 个包（约 0.5 秒）打印一次完整“体检报告”
                    if (print_counter++ % 100 == 0) {
                        ESP_LOGI(TAG, "========== 收到完整控制包 (Len: %d) ==========", len);
                        ESP_LOGI(TAG, "[身份] 目标 Robot ID: %d", (int)cmd_msg.robot_id);
                        
                        ESP_LOGI(TAG, "[底盘速度] Vx: %d, Vy: %d, Vr: %d", 
                                 (int)cmd_msg.cmd_vel.velocity_x, 
                                 (int)cmd_msg.cmd_vel.velocity_y, 
                                 (int)cmd_msg.cmd_vel.velocity_r);
                                 
                        ESP_LOGI(TAG, "[IMU控制] 启用: %s, 目标朝向角: %d", 
                                 cmd_msg.cmd_vel.use_imu ? "TRUE" : "FALSE", 
                                 (int)cmd_msg.cmd_vel.imu_theta);
                                 
                        ESP_LOGI(TAG, "[机构动作] 踢球模式: %d (0=无,1=平射,2=挑射), 充放电时间: %.2f", 
                                 (int)cmd_msg.kick_mode, 
                                 (float)cmd_msg.kick_discharge_time);
                                 
                        ESP_LOGI(TAG, "[吸球电机] 摩擦轮转速: %d", 
                                 (int)cmd_msg.dribble_spin);

                        // 打印反复字段（比如 PID 参数，注意 Nanopb 中通常有 count 变量）
                        if (cmd_msg.angle_pid_count >= 3) {
                            ESP_LOGI(TAG, "[PID参数] P: %d, I: %d, D: %d", 
                                     (int)cmd_msg.angle_pid[0],
                                     (int)cmd_msg.angle_pid[1],
                                     (int)cmd_msg.angle_pid[2]);
                        }
                        
                        ESP_LOGI(TAG, "[其他标志] 调试模式: %s, 需要换边: %s", 
                                 cmd_msg.isdebug ? "TRUE" : "FALSE",
                                 cmd_msg.need_change_team ? "TRUE" : "FALSE");
                        ESP_LOGI(TAG, "===============================================");
                    }

                    // 暂时取消对车的拦截，不管发给谁的都送进底盘（仅用于测试，别放地上跑！）
                    xQueueSend(cmd_queue, &cmd_msg, 0);

                } else {
                    ESP_LOGW(TAG, "❌ Protobuf 解析失败: %s", PB_GET_ERROR(&stream));
                }
            }
        }
    }
}

void udp_status_send_task(void *pvParameters) {
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "创建发送Socket失败");
        vTaskDelete(NULL);
    }

    struct sockaddr_in multicast_addr;
    multicast_addr.sin_family = AF_INET;
    multicast_addr.sin_port = htons(STATUS_MULTICAST_PORT); // 13134
    multicast_addr.sin_addr.s_addr = inet_addr(MULTICAST_IP); // 225.225.225.225

    TickType_t xLastWakeTime = xTaskGetTickCount();
    // 设定 50Hz (20ms) 循环。原代码中是 10Hz，回传是 75Hz。
    const TickType_t xFrequency = pdMS_TO_TICKS(20); 
    uint8_t tx_buffer[512]; 

    ESP_LOGI(TAG, "📡 状态回传启动！组播IP: %s", MULTICAST_IP);

    while (1) {
        ZSS_New_Multicast_Status multi_msg = ZSS_New_Multicast_Status_init_zero;
        
        multi_msg.robot_id = ROBOT_ID;
        multi_msg.team = ZSS_New_Team_BLUE;
        
        // ★ 核心替换：读取底层 STM32 传上来的真实传感器数据，并放大 10 倍！
        multi_msg.battery = (int32_t)(my_robot.device.battery_vol.load() * 10.0f);
        multi_msg.capacitance = (int32_t)(my_robot.device.cap_vol.load() * 10.0f);
        multi_msg.infrared = my_robot.device.have_infrare.load();        
        multi_msg.have_imu = my_robot.device.have_imu.load();
        
        pb_ostream_t stream_multi = pb_ostream_from_buffer(tx_buffer, sizeof(tx_buffer));
        if (pb_encode(&stream_multi, ZSS_New_Multicast_Status_fields, &multi_msg)) {
            sendto(sock, tx_buffer, stream_multi.bytes_written, 0, (struct sockaddr *)&multicast_addr, sizeof(multicast_addr));
        }
        //找到ip后
        if (active_target_ip.load() != 0xFFFFFFFF) { 
            ZSS_New_Robot_Status status_msg = ZSS_New_Robot_Status_init_zero;
            status_msg.robot_id = ROBOT_ID;
            status_msg.team = ZSS_New_Team_BLUE;

            status_msg.battery = (int32_t)(my_robot.device.battery_vol.load() * 10.0f);  
            status_msg.capacitance = (int32_t)(my_robot.device.cap_vol.load() * 10.0f); 
            status_msg.infrared = my_robot.device.have_infrare.load();
            status_msg.have_imu = my_robot.device.have_imu.load();

            status_msg.wheel_encoder_count = 4;
            for(int i = 0; i < 4; i++) {
                status_msg.wheel_encoder[i] = (int32_t)my_robot.device.wheel[i].load(); 
            }

            status_msg.has_odom = true;
            status_msg.odom.poses_count = 1;
            status_msg.odom.poses[0].x = my_robot.pose_x;
            status_msg.odom.poses[0].y = my_robot.pose_y;
            status_msg.odom.poses[0].w = my_robot.pose_w;

            status_msg.imu_data_count = 12;
            status_msg.imu_data[0] = my_robot.device.imu_status.acc_x; 
            status_msg.imu_data[1] = my_robot.device.imu_status.acc_y; 
            status_msg.imu_data[2] = my_robot.device.imu_status.acc_z; 
            status_msg.imu_data[3] = 0;
            
            status_msg.imu_data[4] = my_robot.device.imu_status.omega_x; 
            status_msg.imu_data[5] = my_robot.device.imu_status.omega_y; 
            status_msg.imu_data[6] = my_robot.device.imu_status.omega_z; 
            status_msg.imu_data[7] = 0;
            
            status_msg.imu_data[8] = my_robot.device.imu_status.theta_x; 
            status_msg.imu_data[9] = my_robot.device.imu_status.theta_y; 
            status_msg.imu_data[10] = my_robot.device.imu_status.theta_z; 
            status_msg.imu_data[11] = 0;

            status_msg.imu_theta_z = (int32_t)(my_robot.device.imu_status.theta_z * 100.0f);
            status_msg.imu_omega_z = (int32_t)(my_robot.device.imu_status.omega_z * 100.0f);

            pb_ostream_t stream_uni = pb_ostream_from_buffer(tx_buffer, sizeof(tx_buffer));
            if (pb_encode(&stream_uni, ZSS_New_Robot_Status_fields, &status_msg)) {
                struct sockaddr_in unicast_addr;
                unicast_addr.sin_family = AF_INET;
                unicast_addr.sin_port = htons(STATUS_SINGLE_PORT); 
                unicast_addr.sin_addr.s_addr = active_target_ip.load();
                
                sendto(sock, tx_buffer, stream_uni.bytes_written, 0, (struct sockaddr *)&unicast_addr, sizeof(unicast_addr));
            }
        }

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

static bool s_udp_tasks_created = false; 

static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        esp_wifi_connect();
        ESP_LOGI(TAG, "重连 WiFi...");
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "★ 联网成功！IP: " IPSTR, IP2STR(&event->ip_info.ip));
        
        if (!s_udp_tasks_created) {
            // 创建 UDP 接收任务 (分配 4KB 栈空间，优先级 5)
            xTaskCreate(udp_cmd_receive_task, "udp_rx", 4096, NULL, 5, NULL);
            xTaskCreate(udp_status_send_task, "udp_tx", 4096, NULL, 4, NULL);
            s_udp_tasks_created = true; // 标记为已创建，下次不再执行
            ESP_LOGI(TAG, "UDP 网络任务首次创建完成！");
        } else {
            // 断线重连成功后会走到这里
            ESP_LOGI(TAG, "网络已恢复，UDP 任务之前已存在，继续保持运行。");
        }
    }
}

extern "C" void app_main(void) {
    // 初始化队列：长度为 5 个指令，每个大小为 ZSS_New_Robot_Command 结构体的大小
    cmd_queue = xQueueCreate(5, sizeof(ZSS_New_Robot_Command));

    xTaskCreate(robot_control_task, "control", 4096, NULL, 6, NULL); // 创建底盘控制任务

    // 标准 WiFi 初始化流程
    nvs_flash_init();
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);

    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL);

    wifi_config_t wifi_config = {};
    strcpy((char*)wifi_config.sta.ssid, WIFI_SSID);
    strcpy((char*)wifi_config.sta.password, WIFI_PASS);
    
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_start();
}
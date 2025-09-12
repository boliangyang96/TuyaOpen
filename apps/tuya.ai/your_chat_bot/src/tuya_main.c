/**
 * @file tuya_main.c
 * @brief Implements main audio functionality for IoT device
 *
 * This source file provides the implementation of the main audio functionalities
 * required for an IoT device. It includes functionality for audio processing,
 * device initialization, event handling, and network communication. The
 * implementation supports audio volume control, data point processing, and
 * interaction with the Tuya IoT platform. This file is essential for developers
 * working on IoT applications that require audio capabilities and integration
 * with the Tuya IoT ecosystem.
 *
 * @copyright Copyright (c) 2021-2025 Tuya Inc. All Rights Reserved.
 *
 */

#include "tuya_cloud_types.h"

#include <assert.h>
#include <string.h>
#include "cJSON.h"
#include "tal_api.h"
#include "tuya_config.h"
#include "tuya_iot.h"
#include "tuya_iot_dp.h"
#include "netmgr.h"
#include "tkl_output.h"
#include "tal_cli.h"
#include "tuya_authorize.h"
#if defined(ENABLE_WIFI) && (ENABLE_WIFI == 1)
#include "netconn_wifi.h"
#endif
#if defined(ENABLE_WIRED) && (ENABLE_WIRED == 1)
#include "netconn_wired.h"
#endif
#if defined(ENABLE_LIBLWIP) && (ENABLE_LIBLWIP == 1)
#include "lwip_init.h"
#endif

#if defined(ENABLE_CHAT_DISPLAY) && (ENABLE_CHAT_DISPLAY == 1)
#include "app_display.h"
#endif

#include "board_com_api.h"

#include "app_chat_bot.h"
#include "ai_audio.h"
#include "reset_netcfg.h"
#include "app_system_info.h"
#include "tal_uart.h"

/* Tuya device handle */
tuya_iot_client_t ai_client;

#ifndef PROJECT_VERSION
#define PROJECT_VERSION "1.0.0"
#endif

#define DPID_VOLUME 106

// 串口通信配置
#define UART_MCU_PORT TUYA_UART_NUM_1  // ESP32平台UART1使用GPIO17(TXD)/GPIO18(RXD)
#define UART_BUFFER_SIZE 256

// 涂鸦串口协议定义
#define TUYA_PROTOCOL_HEADER1 0x55
#define TUYA_PROTOCOL_HEADER2 0xAA
#define TUYA_PROTOCOL_VERSION_SEND 0x00
#define TUYA_PROTOCOL_VERSION_RECV 0x03
#define TUYA_CMD_DP_SEND      0x06
#define TUYA_CMD_DP_REPORT    0x07

// DP数据类型定义
#define DP_TYPE_BOOL  0x01
#define DP_TYPE_VALUE 0x02
#define DP_TYPE_ENUM  0x04

// 串口接收缓冲区和状态
static uint8_t uart_rx_buffer[UART_BUFFER_SIZE];
static uint16_t uart_rx_index = 0;
static bool uart_frame_receiving = false;
static uint16_t expected_frame_length = 0;

// 串口接收任务句柄
static THREAD_HANDLE uart_rx_thread = NULL;

static uint8_t _need_reset = 0;

/**
 * @brief 初始化MCU通信串口
 */
static OPERATE_RET mcu_uart_init(void)
{
    TAL_UART_CFG_T uart_cfg = {0};
    uart_cfg.base_cfg.baudrate = 9600;
    uart_cfg.base_cfg.databits = TUYA_UART_DATA_LEN_8BIT;
    uart_cfg.base_cfg.parity = TUYA_UART_PARITY_TYPE_NONE;
    uart_cfg.base_cfg.stopbits = TUYA_UART_STOP_LEN_1BIT;
    uart_cfg.rx_buffer_size = UART_BUFFER_SIZE;
    uart_cfg.open_mode = O_BLOCK;

    OPERATE_RET ret = tal_uart_init(UART_MCU_PORT, &uart_cfg);
    if (ret != OPRT_OK) {
        PR_ERR("MCU UART init failed: %d", ret);
        return ret;
    }

    PR_INFO("MCU UART initialized successfully on port %d", UART_MCU_PORT);
    PR_INFO("ESP32 platform: UART1 automatically configured with GPIO17(TXD) and GPIO18(RXD)");
    return OPRT_OK;
}

/**
 * @brief 计算校验和
 */
static uint8_t calculate_checksum(const uint8_t *data, uint16_t len)
{
    uint32_t sum = 0;
    for (uint16_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return (uint8_t)(sum & 0xFF);
}


/**
 * @brief 解析从MCU接收到的DP数据并上传到云端
 */
static OPERATE_RET parse_and_upload_mcu_dp(const uint8_t *frame_data, uint16_t data_len)
{
    if (data_len < 4) { // 至少需要 dpid + type + len
        PR_ERR("DP data too short: %d", data_len);
        return OPRT_INVALID_PARM;
    }

    uint16_t offset = 0;
    tuya_iot_client_t *client = tuya_iot_client_get();
    
    if (!client || !client->is_activated) {
        PR_WARN("Client not activated, skip DP upload");
        return OPRT_COM_ERROR;
    }

    while (offset < data_len) {
        if (offset + 4 > data_len) {
            PR_ERR("Invalid DP frame at offset %d", offset);
            break;
        }

        uint8_t dp_id = frame_data[offset++];
        uint8_t dp_type = frame_data[offset++];
        uint16_t dp_len = (frame_data[offset] << 8) | frame_data[offset + 1];
        offset += 2;

        if (offset + dp_len > data_len) {
            PR_ERR("DP data length mismatch: expected %d, available %d", dp_len, data_len - offset);
            break;
        }

        dp_obj_t dp_obj = {0};
        dp_obj.id = dp_id;

        bool valid_dp = true;

        switch (dp_type) {
        case DP_TYPE_BOOL:
            if (dp_len != 1) {
                PR_ERR("Invalid bool DP length: %d", dp_len);
                valid_dp = false;
                break;
            }
            dp_obj.type = PROP_BOOL;
            dp_obj.value.dp_bool = (frame_data[offset] != 0);
            PR_DEBUG("Received DP %d (BOOL): %s", dp_id, dp_obj.value.dp_bool ? "true" : "false");
            break;

        case DP_TYPE_VALUE:
            if (dp_len != 4) {
                PR_ERR("Invalid value DP length: %d", dp_len);
                valid_dp = false;
                break;
            }
            dp_obj.type = PROP_VALUE;
            dp_obj.value.dp_value = (frame_data[offset] << 24) | 
                                   (frame_data[offset + 1] << 16) |
                                   (frame_data[offset + 2] << 8) |
                                   frame_data[offset + 3];
            PR_DEBUG("Received DP %d (VALUE): %d", dp_id, dp_obj.value.dp_value);
            break;

        case DP_TYPE_ENUM:
            if (dp_len != 1) {
                PR_ERR("Invalid enum DP length: %d", dp_len);
                valid_dp = false;
                break;
            }
            dp_obj.type = PROP_ENUM;
            dp_obj.value.dp_enum = frame_data[offset];
            PR_DEBUG("Received DP %d (ENUM): %d", dp_id, dp_obj.value.dp_enum);
            break;

        default:
            PR_WARN("Unsupported DP type: %d", dp_type);
            valid_dp = false;
            break;
        }

        if (valid_dp) {
            // 上传DP到云端
            OPERATE_RET ret = tuya_iot_dp_obj_report(client, client->activate.devid, &dp_obj, 1, 0);
            if (ret != OPRT_OK) {
                PR_ERR("Failed to upload DP %d: %d", dp_id, ret);
            } else {
                PR_INFO("Successfully uploaded DP %d to cloud", dp_id);
            }
        }

        offset += dp_len;
    }

    return OPRT_OK;
}

/**
 * @brief 处理接收到的完整涂鸦协议帧
 */
static OPERATE_RET process_tuya_frame(const uint8_t *frame, uint16_t frame_len)
{
    if (frame_len < 7) { // 最小帧长度：header(2) + version(1) + cmd(1) + len(2) + checksum(1)
        PR_ERR("Frame too short: %d", frame_len);
        return OPRT_INVALID_PARM;
    }

    // 验证帧头
    if (frame[0] != TUYA_PROTOCOL_HEADER1 || frame[1] != TUYA_PROTOCOL_HEADER2) {
        PR_ERR("Invalid frame header: %02X %02X", frame[0], frame[1]);
        return OPRT_INVALID_PARM;
    }

    uint8_t version = frame[2];
    uint8_t cmd = frame[3];
    uint16_t data_len = (frame[4] << 8) | frame[5];
    
    // 验证数据长度
    if (frame_len != 6 + data_len + 1) { // header + version + cmd + len + data + checksum
        PR_ERR("Frame length mismatch: expected %d, got %d", 6 + data_len + 1, frame_len);
        return OPRT_INVALID_PARM;
    }

    // 验证校验和
    uint8_t calculated_checksum = calculate_checksum(frame, frame_len - 1);
    if (calculated_checksum != frame[frame_len - 1]) {
        PR_ERR("Checksum mismatch: calculated %02X, received %02X", 
               calculated_checksum, frame[frame_len - 1]);
        return OPRT_INVALID_PARM;
    }

    // 打印接收到的完整帧用于调试
    PR_DEBUG("Received valid frame [%d bytes]:", frame_len);
    for (uint16_t i = 0; i < frame_len; i++) {
        PR_DEBUG_RAW("%02X ", frame[i]);
    }
    PR_DEBUG_RAW("\n");

    // 处理MCU上报的DP数据
    if (version == TUYA_PROTOCOL_VERSION_RECV && cmd == TUYA_CMD_DP_REPORT && data_len > 0) {
        return parse_and_upload_mcu_dp(&frame[6], data_len);
    } else {
        PR_DEBUG("Ignore frame: version=%02X, cmd=%02X", version, cmd);
        return OPRT_OK;
    }
}

/**
 * @brief 发送涂鸦协议数据到MCU
 */
static OPERATE_RET send_tuya_protocol_to_mcu(uint8_t dp_id, uint8_t dp_type, const uint8_t *dp_data, uint16_t dp_data_len)
{
    uint8_t frame[32] = {0};
    uint16_t frame_len = 0;
    
    // 帧头
    frame[frame_len++] = TUYA_PROTOCOL_HEADER1;
    frame[frame_len++] = TUYA_PROTOCOL_HEADER2;
    
    // 版本
    frame[frame_len++] = TUYA_PROTOCOL_VERSION_SEND;
    
    // 命令字
    frame[frame_len++] = TUYA_CMD_DP_SEND;
    
    // 数据长度 (大端格式)
    uint16_t data_len = 1 + 1 + 2 + dp_data_len; // dpid + type + len + data
    frame[frame_len++] = (data_len >> 8) & 0xFF;
    frame[frame_len++] = data_len & 0xFF;
    
    // DP ID
    frame[frame_len++] = dp_id;
    
    // DP 数据类型
    frame[frame_len++] = dp_type;
    
    // DP 数据长度 (大端格式)
    frame[frame_len++] = (dp_data_len >> 8) & 0xFF;
    frame[frame_len++] = dp_data_len & 0xFF;
    
    // DP 数据
    for (uint16_t i = 0; i < dp_data_len; i++) {
        frame[frame_len++] = dp_data[i];
    }
    
    // 校验和
    uint8_t checksum = calculate_checksum(frame, frame_len);
    frame[frame_len++] = checksum;
    
    // 发送数据
    OPERATE_RET ret = tal_uart_write(UART_MCU_PORT, frame, frame_len);
    if (ret != OPRT_OK) {
        PR_ERR("Send to MCU failed: %d", ret);
        return ret;
    }
    
    // 打印发送的数据用于调试
    PR_DEBUG("Send to MCU [%d bytes]:", frame_len);
    for (uint16_t i = 0; i < frame_len; i++) {
        PR_DEBUG_RAW("%02X ", frame[i]);
    }
    PR_DEBUG_RAW("\n");
    
    return OPRT_OK;
}

/**
 * @brief 串口接收任务，持续监听MCU发送的数据
 */
static void uart_rx_task(void *arg)
{
    uint8_t byte;
    int read_len;
    
    PR_INFO("UART RX task started");
    
    while (1) {
        // 尝试读取一个字节
        read_len = tal_uart_read(UART_MCU_PORT, &byte, 1);
        
        if (read_len > 0) {
            // 如果还没有开始接收帧，检查帧头
            if (!uart_frame_receiving) {
                if (uart_rx_index == 0) {
                    if (byte == TUYA_PROTOCOL_HEADER1) {
                        uart_rx_buffer[uart_rx_index++] = byte;
                    } else {
                        // 不是帧头第一字节，重置
                        uart_rx_index = 0;
                    }
                } else if (uart_rx_index == 1) {
                    if (byte == TUYA_PROTOCOL_HEADER2) {
                        uart_rx_buffer[uart_rx_index++] = byte;
                    } else {
                        // 不是帧头第二字节，重置
                        uart_rx_index = 0;
                        if (byte == TUYA_PROTOCOL_HEADER1) {
                            uart_rx_buffer[uart_rx_index++] = byte;
                        }
                    }
                } else if (uart_rx_index < 6) {
                    // 接收版本号、命令字、数据长度
                    uart_rx_buffer[uart_rx_index++] = byte;
                    
                    if (uart_rx_index == 6) {
                        // 已接收到数据长度，计算完整帧长度
                        uint16_t data_len = (uart_rx_buffer[4] << 8) | uart_rx_buffer[5];
                        expected_frame_length = 6 + data_len + 1; // header + version + cmd + len + data + checksum
                        
                        if (expected_frame_length > UART_BUFFER_SIZE) {
                            PR_ERR("Frame too large: %d bytes, max %d", expected_frame_length, UART_BUFFER_SIZE);
                            uart_rx_index = 0;
                            uart_frame_receiving = false;
                            continue;
                        }
                        
                        uart_frame_receiving = true;
                        PR_DEBUG("Start receiving frame, expected length: %d", expected_frame_length);
                    }
                }
            } else {
                // 正在接收帧数据
                uart_rx_buffer[uart_rx_index++] = byte;
                
                // 检查是否接收完整帧
                if (uart_rx_index >= expected_frame_length) {
                    PR_DEBUG("Frame complete, processing...");
                    
                    // 处理完整的帧
                    process_tuya_frame(uart_rx_buffer, uart_rx_index);
                    
                    // 重置接收状态
                    uart_rx_index = 0;
                    uart_frame_receiving = false;
                    expected_frame_length = 0;
                }
            }
            
            // 防止缓冲区溢出
            if (uart_rx_index >= UART_BUFFER_SIZE) {
                PR_ERR("UART RX buffer overflow, reset");
                uart_rx_index = 0;
                uart_frame_receiving = false;
                expected_frame_length = 0;
            }
        } else {
            // 没有数据，短暂延时避免占用过多CPU
            tal_system_sleep(10); // 10ms
        }
    }
}

/**
 * @brief 启动串口接收任务
 */
static OPERATE_RET start_uart_rx_task(void)
{
    THREAD_CFG_T thrd_param = {2048, 4, "uart_rx_task"};
    
    OPERATE_RET ret = tal_thread_create_and_start(&uart_rx_thread, NULL, NULL, uart_rx_task, NULL, &thrd_param);
    if (ret != OPRT_OK) {
        PR_ERR("Failed to create UART RX task: %d", ret);
        return ret;
    }
    
    PR_INFO("UART RX task created successfully");
    return OPRT_OK;
}

/**
 * @brief user defined log output api, in this demo, it will use uart0 as log-tx
 *
 * @param str log string
 * @return void
 */
void user_log_output_cb(const char *str)
{
    tal_uart_write(TUYA_UART_NUM_0, (const uint8_t *)str, strlen(str));
}

/**
 * @brief user defined upgrade notify callback, it will notify device a OTA request received
 *
 * @param client device info
 * @param upgrade the upgrade request info
 * @return void
 */
void user_upgrade_notify_on(tuya_iot_client_t *client, cJSON *upgrade)
{
    PR_INFO("----- Upgrade information -----");
    PR_INFO("OTA Channel: %d", cJSON_GetObjectItem(upgrade, "type")->valueint);
    PR_INFO("Version: %s", cJSON_GetObjectItem(upgrade, "version")->valuestring);
    PR_INFO("Size: %s", cJSON_GetObjectItem(upgrade, "size")->valuestring);
    PR_INFO("MD5: %s", cJSON_GetObjectItem(upgrade, "md5")->valuestring);
    PR_INFO("HMAC: %s", cJSON_GetObjectItem(upgrade, "hmac")->valuestring);
    PR_INFO("URL: %s", cJSON_GetObjectItem(upgrade, "url")->valuestring);
    PR_INFO("HTTPS URL: %s", cJSON_GetObjectItem(upgrade, "httpsUrl")->valuestring);
}

OPERATE_RET audio_dp_obj_proc(dp_obj_recv_t *dpobj)
{
    uint32_t index = 0;
    for (index = 0; index < dpobj->dpscnt; index++) {
        dp_obj_t *dp = dpobj->dps + index;
        PR_DEBUG("idx:%d dpid:%d type:%d ts:%u", index, dp->id, dp->type, dp->time_stamp);

        // 处理所有可下发可上报的DP，发送到MCU
        uint8_t dp_data[8] = {0};
        uint16_t dp_data_len = 0;
        uint8_t dp_type = 0;
        bool send_to_mcu = true;

        switch (dp->id) {
        case 1: { // 净化器开关 - bool类型
            dp_type = DP_TYPE_BOOL;
            dp_data_len = 1;
            dp_data[0] = dp->value.dp_bool ? 0x01 : 0x00;
            PR_DEBUG("Switch: %s", dp->value.dp_bool ? "ON" : "OFF");
            break;
        }
        case 3: { // 净化模式 - enum类型
            dp_type = DP_TYPE_ENUM;
            dp_data_len = 1;
            dp_data[0] = (uint8_t)dp->value.dp_enum;
            PR_DEBUG("Mode enum: %d -> 0x%02X", dp->value.dp_enum, dp_data[0]);
            break;
        }
        case 6: { // 负离子 - bool类型
            dp_type = DP_TYPE_BOOL;
            dp_data_len = 1;
            dp_data[0] = dp->value.dp_bool ? 0x01 : 0x00;
            PR_DEBUG("Anion: %s", dp->value.dp_bool ? "ON" : "OFF");
            break;
        }
        case 7: { // 童锁 - bool类型
            dp_type = DP_TYPE_BOOL;
            dp_data_len = 1;
            dp_data[0] = dp->value.dp_bool ? 0x01 : 0x00;
            PR_DEBUG("Child lock: %s", dp->value.dp_bool ? "ON" : "OFF");
            break;
        }
        case 9: { // 杀菌灯 - bool类型
            dp_type = DP_TYPE_BOOL;
            dp_data_len = 1;
            dp_data[0] = dp->value.dp_bool ? 0x01 : 0x00;
            PR_DEBUG("UV: %s", dp->value.dp_bool ? "ON" : "OFF");
            break;
        }
        case 18: { // 定时 - enum类型
            dp_type = DP_TYPE_ENUM;
            dp_data_len = 1;
            dp_data[0] = (uint8_t)dp->value.dp_enum;
            PR_DEBUG("Countdown enum: %d -> 0x%02X", dp->value.dp_enum, dp_data[0]);
            break;
        }
        case 101: { // 四色灯白光亮度 - value类型
            dp_type = DP_TYPE_VALUE;
            dp_data_len = 4;
            uint32_t value = (uint32_t)dp->value.dp_value;
            dp_data[0] = (value >> 24) & 0xFF;
            dp_data[1] = (value >> 16) & 0xFF;
            dp_data[2] = (value >> 8) & 0xFF;
            dp_data[3] = value & 0xFF;
            PR_DEBUG("Bright value: %d", dp->value.dp_value);
            break;
        }
        case 102: { // 灯光场景 - enum类型
            dp_type = DP_TYPE_ENUM;
            dp_data_len = 1;
            dp_data[0] = (uint8_t)dp->value.dp_enum;
            PR_DEBUG("Scene enum: %d -> 0x%02X", dp->value.dp_enum, dp_data[0]);
            break;
        }
        case 103: { // 空气质量指示灯 - bool类型
            dp_type = DP_TYPE_BOOL;
            dp_data_len = 1;
            dp_data[0] = dp->value.dp_bool ? 0x01 : 0x00;
            PR_DEBUG("Indicator: %s", dp->value.dp_bool ? "ON" : "OFF");
            break;
        }
        case 104: { // 四色灯开关 - bool类型
            dp_type = DP_TYPE_BOOL;
            dp_data_len = 1;
            dp_data[0] = dp->value.dp_bool ? 0x01 : 0x00;
            PR_DEBUG("LED Switch: %s", dp->value.dp_bool ? "ON" : "OFF");
            break;
        }
        case DPID_VOLUME: { // 音量设置 - 保持原有逻辑，不发送到MCU
            uint8_t volume = dp->value.dp_value;
            PR_DEBUG("volume:%d", volume);
            ai_audio_set_volume(volume);
#if defined(ENABLE_CHAT_DISPLAY) && (ENABLE_CHAT_DISPLAY == 1)
            char volume_str[20] = {0};
            snprintf(volume_str, sizeof(volume_str), "%s%d", VOLUME, volume);
            app_display_send_msg(TY_DISPLAY_TP_NOTIFICATION, (uint8_t *)volume_str, strlen(volume_str));
#endif
            send_to_mcu = false; // 不发送到MCU，保持原有逻辑
            break;
        }
        case 107: { // 激光灯模式 - enum类型
            dp_type = DP_TYPE_ENUM;
            dp_data_len = 1;
            dp_data[0] = (uint8_t)dp->value.dp_enum;
            PR_DEBUG("Laser light mode enum: %d -> 0x%02X", dp->value.dp_enum, dp_data[0]);
            break;
        }
        case 108: { // 投影灯模式 - enum类型
            dp_type = DP_TYPE_ENUM;
            dp_data_len = 1;
            dp_data[0] = (uint8_t)dp->value.dp_enum;
            PR_DEBUG("Night light mode enum: %d -> 0x%02X", dp->value.dp_enum, dp_data[0]);
            break;
        }
        default:
            send_to_mcu = false; // 不需要发送到MCU的DP
            break;
        }

        // 发送到MCU
        if (send_to_mcu && dp_data_len > 0) {
            OPERATE_RET ret = send_tuya_protocol_to_mcu(dp->id, dp_type, dp_data, dp_data_len);
            if (ret != OPRT_OK) {
                PR_ERR("Failed to send DP %d to MCU: %d", dp->id, ret);
            } else {
                PR_INFO("Successfully sent DP %d to MCU", dp->id);
            }
        }
    }

    return OPRT_OK;
}

OPERATE_RET ai_audio_volume_upload(void)
{
    tuya_iot_client_t *client = tuya_iot_client_get();
    dp_obj_t dp_obj = {0};

    uint8_t volume = ai_audio_get_volume();

    dp_obj.id = DPID_VOLUME;
    dp_obj.type = PROP_VALUE;
    dp_obj.value.dp_value = volume;

    PR_DEBUG("DP upload volume:%d", volume);

    return tuya_iot_dp_obj_report(client, client->activate.devid, &dp_obj, 1, 0);
}

/**
 * @brief user defined event handler
 *
 * @param client device info
 * @param event the event info
 * @return void
 */
void user_event_handler_on(tuya_iot_client_t *client, tuya_event_msg_t *event)
{
    PR_DEBUG("Tuya Event ID:%d(%s)", event->id, EVENT_ID2STR(event->id));
    PR_INFO("Device Free heap %d", tal_system_get_free_heap_size());

    switch (event->id) {
    case TUYA_EVENT_BIND_START:
        PR_INFO("Device Bind Start!");
        if (_need_reset == 1) {
            PR_INFO("Device Reset!");
            tal_system_reset();
        }

        ai_audio_player_play_alert(AI_AUDIO_ALERT_NETWORK_CFG);
        break;

    case TUYA_EVENT_BIND_TOKEN_ON:
        break;

    /* MQTT with tuya cloud is connected, device online */
    case TUYA_EVENT_MQTT_CONNECTED:
        PR_INFO("Device MQTT Connected!");
        tal_event_publish(EVENT_MQTT_CONNECTED, NULL);

        static uint8_t first = 1;
        if (first) {
            first = 0;

#if defined(ENABLE_CHAT_DISPLAY) && (ENABLE_CHAT_DISPLAY == 1)
            UI_WIFI_STATUS_E wifi_status = UI_WIFI_STATUS_GOOD;
            app_display_send_msg(TY_DISPLAY_TP_NETWORK, (uint8_t *)&wifi_status, sizeof(UI_WIFI_STATUS_E));
#endif

            ai_audio_player_play_alert(AI_AUDIO_ALERT_NETWORK_CONNECTED);
            ai_audio_volume_upload();
        }
        break;

    /* MQTT with tuya cloud is disconnected, device offline */
    case TUYA_EVENT_MQTT_DISCONNECT:
        PR_INFO("Device MQTT DisConnected!");
        tal_event_publish(EVENT_MQTT_DISCONNECTED, NULL);
        break;

    /* RECV upgrade request */
    case TUYA_EVENT_UPGRADE_NOTIFY:
        user_upgrade_notify_on(client, event->value.asJSON);
        break;

    /* Sync time with tuya Cloud */
    case TUYA_EVENT_TIMESTAMP_SYNC:
        PR_INFO("Sync timestamp:%d", event->value.asInteger);
        tal_time_set_posix(event->value.asInteger, 1);
        break;

    case TUYA_EVENT_RESET:
        PR_INFO("Device Reset:%d", event->value.asInteger);

        _need_reset = 1;
        break;

    /* RECV OBJ DP */
    case TUYA_EVENT_DP_RECEIVE_OBJ: {
        dp_obj_recv_t *dpobj = event->value.dpobj;
        PR_DEBUG("SOC Rev DP Cmd t1:%d t2:%d CNT:%u", dpobj->cmd_tp, dpobj->dtt_tp, dpobj->dpscnt);
        if (dpobj->devid != NULL) {
            PR_DEBUG("devid.%s", dpobj->devid);
        }

        audio_dp_obj_proc(dpobj);

        tuya_iot_dp_obj_report(client, dpobj->devid, dpobj->dps, dpobj->dpscnt, 0);

    } break;

    /* RECV RAW DP */
    case TUYA_EVENT_DP_RECEIVE_RAW: {
        dp_raw_recv_t *dpraw = event->value.dpraw;
        PR_DEBUG("SOC Rev DP Cmd t1:%d t2:%d", dpraw->cmd_tp, dpraw->dtt_tp);
        if (dpraw->devid != NULL) {
            PR_DEBUG("devid.%s", dpraw->devid);
        }

        uint32_t index = 0;
        dp_raw_t *dp = &dpraw->dp;
        PR_DEBUG("dpid:%d type:RAW len:%d data:", dp->id, dp->len);
        for (index = 0; index < dp->len; index++) {
            PR_DEBUG_RAW("%02x", dp->data[index]);
        }

        tuya_iot_dp_raw_report(client, dpraw->devid, &dpraw->dp, 3);

    } break;

    default:
        break;
    }
}

/**
 * @brief user defined network check callback, it will check the network every 1sec,
 *        in this demo it alwasy return ture due to it's a wired demo
 *
 * @return true
 * @return false
 */
bool user_network_check(void)
{
    netmgr_status_e status = NETMGR_LINK_DOWN;
    netmgr_conn_get(NETCONN_AUTO, NETCONN_CMD_STATUS, &status);
    return status == NETMGR_LINK_DOWN ? false : true;
}

void user_main(void)
{
    int ret = OPRT_OK;

    //! open iot development kit runtim init
    cJSON_InitHooks(&(cJSON_Hooks){.malloc_fn = tal_malloc, .free_fn = tal_free});
    tal_log_init(TAL_LOG_LEVEL_DEBUG, 1024, (TAL_LOG_OUTPUT_CB)tkl_log_output);

    PR_NOTICE("Application information:");
    PR_NOTICE("Project name:        %s", PROJECT_NAME);
    PR_NOTICE("App version:         %s", PROJECT_VERSION);
    PR_NOTICE("Compile time:        %s", __DATE__);
    PR_NOTICE("TuyaOpen version:    %s", OPEN_VERSION);
    PR_NOTICE("TuyaOpen commit-id:  %s", OPEN_COMMIT);
    PR_NOTICE("Platform chip:       %s", PLATFORM_CHIP);
    PR_NOTICE("Platform board:      %s", PLATFORM_BOARD);
    PR_NOTICE("Platform commit-id:  %s", PLATFORM_COMMIT);

    tal_kv_init(&(tal_kv_cfg_t){
        .seed = "vmlkasdh93dlvlcy",
        .key = "dflfuap134ddlduq",
    });
    tal_sw_timer_init();
    tal_workq_init();
    tal_cli_init();
    tuya_authorize_init();

    reset_netconfig_start();

    tuya_iot_license_t license;

    if (OPRT_OK != tuya_authorize_read(&license)) {
        license.uuid = TUYA_OPENSDK_UUID;
        license.authkey = TUYA_OPENSDK_AUTHKEY;
        PR_WARN("Replace the TUYA_OPENSDK_UUID and TUYA_OPENSDK_AUTHKEY contents, otherwise the demo cannot work.\n \
                Visit https://platform.tuya.com/purchase/index?type=6 to get the open-sdk uuid and authkey.");
    }

    /* Initialize Tuya device configuration */
    ret = tuya_iot_init(&ai_client, &(const tuya_iot_config_t){
                                        .software_ver = PROJECT_VERSION,
                                        .productkey = TUYA_PRODUCT_ID,
                                        .uuid = license.uuid,
                                        .authkey = license.authkey,
                                        // .firmware_key      = TUYA_DEVICE_FIRMWAREKEY,
                                        .event_handler = user_event_handler_on,
                                        .network_check = user_network_check,
                                    });
    assert(ret == OPRT_OK);

#if defined(ENABLE_LIBLWIP) && (ENABLE_LIBLWIP == 1)
    TUYA_LwIP_Init();
#endif

    // network init
    netmgr_type_e type = 0;
#if defined(ENABLE_WIFI) && (ENABLE_WIFI == 1)
    type |= NETCONN_WIFI;
#endif
#if defined(ENABLE_WIRED) && (ENABLE_WIRED == 1)
    type |= NETCONN_WIRED;
#endif
    netmgr_init(type);
#if defined(ENABLE_WIFI) && (ENABLE_WIFI == 1)
    netmgr_conn_set(NETCONN_WIFI, NETCONN_CMD_NETCFG, &(netcfg_args_t){.type = NETCFG_TUYA_BLE});
#endif

    PR_DEBUG("tuya_iot_init success");

    ret = board_register_hardware();
    if (ret != OPRT_OK) {
        PR_ERR("board_register_hardware failed");
    }

    // 初始化MCU通信串口
    ret = mcu_uart_init();
    if (ret != OPRT_OK) {
        PR_ERR("mcu_uart_init failed: %d", ret);
    } else {
        PR_INFO("MCU UART communication initialized successfully");
        
        // 启动串口接收任务
        ret = start_uart_rx_task();
        if (ret != OPRT_OK) {
            PR_ERR("start_uart_rx_task failed: %d", ret);
        } else {
            PR_INFO("UART RX task started successfully");
        }
    }

    ret = app_chat_bot_init();
    if (ret != OPRT_OK) {
        PR_ERR("tuya_audio_recorde_init failed");
    }

    app_system_info();

    /* Start tuya iot task */
    tuya_iot_start(&ai_client);

    tkl_wifi_set_lp_mode(0, 0);

    reset_netconfig_check();

    for (;;) {
        /* Loop to receive packets, and handles client keepalive */
        tuya_iot_yield(&ai_client);
    }
}

/**
 * @brief main
 *
 * @param argc
 * @param argv
 * @return void
 */
#if OPERATING_SYSTEM == SYSTEM_LINUX
void main(int argc, char *argv[])
{
    user_main();
}
#else

/* Tuya thread handle */
static THREAD_HANDLE ty_app_thread = NULL;

/**
 * @brief  task thread
 *
 * @param[in] arg:Parameters when creating a task
 * @return none
 */
static void tuya_app_thread(void *arg)
{
    user_main();

    tal_thread_delete(ty_app_thread);
    ty_app_thread = NULL;
}

void tuya_app_main(void)
{
    THREAD_CFG_T thrd_param = {4096, 4, "tuya_app_main"};
    tal_thread_create_and_start(&ty_app_thread, NULL, NULL, tuya_app_thread, NULL, &thrd_param);
}
#endif

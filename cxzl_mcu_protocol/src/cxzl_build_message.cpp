/*
cxzl_build_message.cpp
协议消息编码和组包实现（包括CAN消息处理等）by wlyin 2025/11/19
*/
#include "cxzl_build_message.h"
#include "cxzl_dc200_protocol_mcu.h"
#include "cxzl_log.h"
#include <cstring>

#define MAX_SEND_SIZE 2048

uint8_t ProtocolMessageBuilder::can_len_to_dlc(int len) {
    if (len <= 8) return len;
    if (len <= 12) return 9;
    if (len <= 16) return 10;
    if (len <= 20) return 11;
    if (len <= 24) return 12;
    if (len <= 32) return 13;
    if (len <= 48) return 14;
    if (len <= 64) return 15;
    return 0;
}

bool ProtocolMessageBuilder::validate_can_frame_params(bool is_extended, int len) {
    if (len < 0) {
        return false;
    }
    
    if (!is_extended && len > 8) {
        return false;  // 标准帧最多 8 字节
    }
    
    if (is_extended && len > 64) {
        return false;  // 扩展帧最多 64 字节
    }
    
    return true;
}

//构建普通的can数据帧
int ProtocolMessageBuilder::build_can_frame(bool is_extended, bool is_remote, uint32_t can_id,
                                           const uint8_t* data, int len, 
                                           uint8_t* output, int output_max) {
    // 参数检查
    if (output == nullptr || output_max < 5) {
        return 0;  // 至少需要帧信息(1) + ID(4) = 5字节
    }
    
    // 数据长度检查
    if (!validate_can_frame_params(is_extended, len)) {
        return 0;
    }
    
    // 计算所需空间
    int required_size = 5 + len;  // 帧信息(1) + ID(4) + 数据
    if (required_size > output_max) {
        return 0;  // 输出缓冲区不足
    }
    
    int pos = 0;
    
    // 1. 构造帧信息
    uint8_t frame_info = 0;
    
    // Bit7: FF 帧类型
    if (is_extended) {
        frame_info |= CAN_FF_EXTENDED;  // 0x80
    } else {
        frame_info |= CAN_FF_STANDARD;  // 0x00
    }
    
    // Bit6: RTR 远程帧
    if (is_remote) {
        frame_info |= CAN_RTR_REMOTE;   // 0x40
    } else {
        frame_info |= CAN_RTR_DATA;     // 0x00
    }
    
    // Bit3-0: DLC 数据长度编码
    uint8_t dlc = can_len_to_dlc(len);
    frame_info |= (dlc & CAN_DLC_MASK);  // 取低 4 位
    
    output[pos++] = frame_info;
    
    // 2. CAN ID 4字节，高位在前
    output[pos++] = (can_id >> 24) & 0xFF;
    output[pos++] = (can_id >> 16) & 0xFF;
    output[pos++] = (can_id >> 8) & 0xFF;
    output[pos++] = can_id & 0xFF;
    
    // 3. CAN 数据
    if (len > 0 && data != nullptr) {
        std::memcpy(output + pos, data, len);
        pos += len;
    }
    
    return pos;
}


int ProtocolMessageBuilder::build_get_mcu_ver_cmd(uint8_t* output, int output_max) {
    // 最少需要 1 字节：命令类型(1)
    if (output == nullptr || output_max < 1) {
        return 0;
    }
    
    int pos = 0;
    
    // 固定命令类型：0x00 (GET_MCU_VER)
    output[pos++] = 0x00;
    
    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_MCU_VER command: %d bytes", pos);
    
    return pos;
}



bool ProtocolMessageBuilder::parse_get_mcu_ver_ack(const uint8_t* data, int data_len,
                                                   uint8_t& major_version,
                                                   uint8_t& minor_version,
                                                   uint8_t& patch_version) {
    // 最少需要 4 字节：应答命令ID(1) + 主版本号(1) + 次版本号(1) + 修订号(1)
    if (data == nullptr || data_len < 4) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_MCU_VER_ACK data length: %d (expected >= 4)", data_len);
        return false;
    }
    
    // 验证应答命令ID
    if (data[0] != 0x80) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_MCU_VER_ACK response type: 0x%02X (expected 0x80)", data[0]);
        return false;
    }
    
    // 提取版本号
    major_version = data[1];
    minor_version = data[2];
    patch_version = data[3];
    
    LOG_INFO(ErrorCode::ERR_NONE,
             "GET_MCU_VER_ACK received: MCU Version = %u.%u.%u",
             major_version, minor_version, patch_version);
    
    return true;
}



bool ProtocolMessageBuilder::get_mcu_ver_sync(TcpServer* server,
                                              uint8_t& major_version,
                                              uint8_t& minor_version,
                                              uint8_t& patch_version,
                                              int timeout_ms) {
    // 参数检查
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }
    
    //构建 GET_MCU_VER 命令
    uint8_t cmd_buffer[256];
    int cmd_len = build_get_mcu_ver_cmd(cmd_buffer, sizeof(cmd_buffer));
    
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build GET_MCU_VER command");
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_MCU_VER command: %d bytes", cmd_len);
    
    //同步发送命令并等待回复
    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND, 
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "GET_MCU_VER command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Received GET_MCU_VER ACK response: %zu bytes", response_len);
    
    //解析 MCU 返回的版本号
    if (!parse_get_mcu_ver_ack(response_buffer, (int)response_len,
                               major_version, minor_version, patch_version)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse GET_MCU_VER ACK response");
        return false;
    }
    
    //反馈获取是否成功
    LOG_INFO(ErrorCode::ERR_NONE,
             "GET_MCU_VER completed successfully: Version = %u.%u.%u",
             major_version, minor_version, patch_version);
    
    return true;
}



int ProtocolMessageBuilder::build_gpio_pout_cmd(uint8_t gpio1_pout, uint8_t gpio2_pout, uint8_t gpio3_pout, uint8_t gpio4_pout,
                                               uint8_t* output, int output_max) {
    // 最少需要 7 字节：命令类型(1) + GPIO1_POUT(1) + GPIO2_POUT(1) + GPIO3_POUT(1) + 
    //                    GPIO4_POUT(1) + GPIO1_PIO(1) + SYS_PPS(1)
    if (output == nullptr || output_max < 7) {
        return 0;
    }
    
    // 参数验证：所有参数必须为 0 或 1
    if (gpio1_pout > 1 || gpio2_pout > 1 || gpio3_pout > 1 || gpio4_pout > 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GPIO pin values: all must be 0 or 1");
        return 0;
    }
    
    int pos = 0;
    
    // 固定命令类型：0x05 (SET_GPIO_POUT)
    output[pos++] = 0x05;

    // GPIO 引脚输出级别
    output[pos++] = gpio1_pout;
    output[pos++] = gpio2_pout;
    output[pos++] = gpio3_pout;
    output[pos++] = gpio4_pout;

    // GPIO1-PIO 和 SYS_PPS
    output[pos++] = 0;  // 固定0
    output[pos++] = 0;  // 固定0

    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }
    
    return pos;
}


bool ProtocolMessageBuilder::parse_gpio_pout_ack(const uint8_t* data, int data_len) {
    // 最少需要 1 字节：应答命令ID(1)
    if (data == nullptr || data_len < 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SET_GPIO_POUT_ACK data length: %d (expected >= 1)", data_len);
        return false;
    }
    
    // 验证应答命令ID
    if (data[0] != 0x85) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SET_GPIO_POUT_ACK response type: 0x%02X (expected 0x85)", data[0]);
        return false;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "SET_GPIO_POUT command accepted by MCU (ACK: 0x85)");
    return true;
}


//设置gpio
bool ProtocolMessageBuilder::set_gpio_pout_sync(TcpServer* server,
                                               uint8_t gpio1_pout, uint8_t gpio2_pout, uint8_t gpio3_pout, uint8_t gpio4_pout,
                                               int timeout_ms) {
    // 参数检查
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }
    
    //构建 GPIO 输出命令
    uint8_t cmd_buffer[256];
    int cmd_len = build_gpio_pout_cmd(gpio1_pout, gpio2_pout, gpio3_pout, gpio4_pout,
                                      cmd_buffer, sizeof(cmd_buffer));
    
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build GPIO POUT command");
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GPIO POUT command: %d bytes", cmd_len);
    
    //发送命令并等待回复
    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND, 
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "GPIO POUT command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Received GPIO POUT ACK response: %zu bytes", response_len);
    
    //解析 MCU 返回的应答
    if (!parse_gpio_pout_ack(response_buffer, (int)response_len)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse GPIO POUT ACK response");
        return false;
    }
    
    //反馈设置是否成功
    LOG_INFO(ErrorCode::ERR_NONE, "GPIO POUT set successfully: GPIO1=%d, GPIO2=%d, GPIO3=%d, GPIO4=%d",
             gpio1_pout, gpio2_pout, gpio3_pout, gpio4_pout);
    
    return true;
}




// 构建CAN过滤器配置命令（支持批量）
int ProtocolMessageBuilder::build_can_filter_cmd(uint8_t can_hardlink, const CanFilterConfig* filters, int count, 
                                                  uint8_t* output, int output_max) {
    // 参数检查
    if (output == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA, "Output buffer is nullptr");
        return 0;
    }
    
    if (filters == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA, "Filters pointer is nullptr");
        return 0;
    }
    
    if (can_hardlink > 5) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid CAN hardlink: %d (must be 0-5)", can_hardlink);
        return 0;
    }
    
    if (count <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid filter count: %d (must be > 0)", count);
        return 0;
    }
    
    // 检查单通道的过滤器数量限制
    int max_filter_count = 0;
    switch (can_hardlink) {
        case 0: max_filter_count = 15; break;
        case 1:
        case 2: max_filter_count = 13; break;
        case 3:
        case 4:
        case 5: max_filter_count = 6; break;
        default:
            LOG_WARNING(ErrorCode::ERR_BADDATA,
                        "Invalid CAN hardlink: %d", can_hardlink);
            return 0;
    }
    
    if (count > max_filter_count) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Too many filters for CAN%d: %d (max %d)", can_hardlink, count, max_filter_count);
        return 0;
    }
    
    // 计算所需的缓冲区大小：1字节命令ID + 1字节通道号 + count*8字节过滤器数据
    int required_size = 2 + (count * 8);
    if (output_max < required_size) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Output buffer too small: need >= %d bytes, got %d", required_size, output_max);
        return 0;
    }
    
    int pos = 0;
    
    // 固定命令类型：0x0B (SET_CAN_FILTER)
    output[pos++] = 0x0B;
    
    // CAN硬件通道号
    output[pos++] = can_hardlink;
    
    // 添加所有过滤器配置
    for (int i = 0; i < count; i++) {
        const CanFilterConfig& cfg = filters[i];
        
        // 参数验证
        if (cfg.dir > 1 || cfg.id_type > 1 || cfg.fd_enable > 1) {
            LOG_WARNING(ErrorCode::ERR_BADDATA,
                        "Invalid CAN filter parameters at index %d: dir=%d, id_type=%d, fd_enable=%d",
                        i, cfg.dir, cfg.id_type, cfg.fd_enable);
            return 0;
        }
        
        if (cfg.data_len > 15) {
            LOG_WARNING(ErrorCode::ERR_BADDATA,
                        "Invalid CAN data length code at index %d: %d (must be 0-15)", i, cfg.data_len);
            return 0;
        }
        
        // CAN ID (32位，小端序)
        output[pos++] = (uint8_t)(cfg.can_id & 0xFF);
        output[pos++] = (uint8_t)((cfg.can_id >> 8) & 0xFF);
        output[pos++] = (uint8_t)((cfg.can_id >> 16) & 0xFF);
        output[pos++] = (uint8_t)((cfg.can_id >> 24) & 0xFF);
        
        // 传输方向
        output[pos++] = cfg.dir;
        
        // ID类型
        output[pos++] = cfg.id_type;
        
        // 数据长度编码
        output[pos++] = cfg.data_len;
        
        // CAN FD使能
        output[pos++] = cfg.fd_enable;
    }
    
    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE,
              "Built CAN%d filter command: %d filters, %d bytes total", can_hardlink, count, pos);
    
    return pos;
}


// 解析CAN过滤器配置应答
bool ProtocolMessageBuilder::parse_can_filter_ack(const uint8_t* data, int data_len) {
    // 最少需要 1 字节：应答命令ID(1)
    if (data == nullptr || data_len < 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SET_CAN_FILTER_ACK data length: %d (expected >= 1)", data_len);
        return false;
    }
    
    // 验证应答命令ID
    if (data[0] != 0x8B) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SET_CAN_FILTER_ACK response type: 0x%02X (expected 0x8B)", data[0]);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "SET_CAN_FILTER command accepted by MCU (ACK: 0x8B)");
    return true;
}


// 设置CAN过滤器（单通道）
bool ProtocolMessageBuilder::set_can_filter_sync(TcpServer* server, uint8_t can_hardlink, const CanFilterConfig* filters, 
                                                 int count, int timeout_ms) {
    // 参数检查
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }
    
    if (filters == nullptr || count <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid filters pointer or count");
        return false;
    }
    
    if (can_hardlink > 5) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid CAN hardlink: %d (must be 0-5)", can_hardlink);
        return false;
    }
    
    // 构建 CAN 过滤器命令
    uint8_t cmd_buffer[512];
    int cmd_len = build_can_filter_cmd(can_hardlink, filters, count, cmd_buffer, sizeof(cmd_buffer));
    
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build CAN filter command");
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built CAN%d filter command: %d bytes for %d filters", can_hardlink, cmd_len, count);
    
    // 发送命令并等待回复
    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "CAN filter command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Received CAN filter ACK response: %zu bytes", response_len);
    
    // 解析 MCU 返回的应答
    if (!parse_can_filter_ack(response_buffer, (int)response_len)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse CAN filter ACK response");
        return false;
    }
    
    // 反馈配置是否成功
    LOG_INFO(ErrorCode::ERR_NONE,
             "CAN filters set successfully: %d filters configured", count);
    
    return true;
}


// 构建获取CAN过滤器命令
int ProtocolMessageBuilder::build_get_can_filter_cmd(uint8_t can_hardlink, uint8_t* output, int output_max) {
    // 参数检查
    if (output == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA, "Output buffer is nullptr");
        return 0;
    }
    
    if (can_hardlink > 5) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid CAN hardlink: %d (must be 0-5)", can_hardlink);
        return 0;
    }
    
    // 需要至少2字节：命令ID(1) + CAN_HARDLINK(1)
    if (output_max < 2) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Output buffer too small: need >= 2 bytes, got %d", output_max);
        return 0;
    }
    
    int pos = 0;
    
    // 固定命令类型：0x0C (GET_CAN_FILTER)
    output[pos++] = 0x0C;
    
    // CAN硬件通道
    output[pos++] = can_hardlink;
    
    LOG_DEBUG(ErrorCode::ERR_NONE,
              "Built GET_CAN_FILTER command for CAN%d, %d bytes", can_hardlink, pos);
    
    return pos;
}


// 解析获取CAN过滤器应答
bool ProtocolMessageBuilder::parse_get_can_filter_ack(const uint8_t* data, int data_len, 
                                                      uint8_t& can_hardlink,
                                                      CanFilterConfig* filters, 
                                                      uint16_t& filter_count) {
    // 最少需要 2 字节：应答命令ID(1) + CAN_HARDLINK(1)
    if (data == nullptr || data_len < 2) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_CAN_FILTER_ACK data length: %d (expected >= 2)", data_len);
        return false;
    }
    
    if (filters == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid filters pointer (nullptr)");
        return false;
    }
    
    // 验证应答命令ID
    if (data[0] != 0x8C) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_CAN_FILTER_ACK response type: 0x%02X (expected 0x8C)", data[0]);
        return false;
    }
    
    // 提取CAN通道号
    can_hardlink = data[1];
    if (can_hardlink > 5) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid CAN hardlink in response: %d (must be 0-5)", can_hardlink);
        return false;
    }
    
    // 计算过滤器数量（每个过滤器8字节）
    int remaining = data_len - 2;  // 去掉应答ID和通道号
    
    if (remaining % 8 != 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid filter data length: %d bytes (must be multiple of 8)", remaining);
        return false;
    }
    
    filter_count = remaining / 8;
    
    // 最多16个过滤器
    if (filter_count > 16) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Too many filters in response: %d (max 16)", filter_count);
        filter_count = 16;
    }
    
    // 解析每个过滤器
    int pos = 2;  // 从第3字节开始（跳过应答ID和通道号）
    
    for (uint16_t i = 0; i < filter_count; i++) {
        CanFilterConfig& cfg = filters[i];
        
        // CAN_ID (32位，小端序)
        uint32_t can_id = 0;
        can_id |= (uint32_t)data[pos] & 0xFF;
        can_id |= ((uint32_t)data[pos + 1] & 0xFF) << 8;
        can_id |= ((uint32_t)data[pos + 2] & 0xFF) << 16;
        can_id |= ((uint32_t)data[pos + 3] & 0xFF) << 24;
        
        cfg.can_id = can_id;
        cfg.dir = data[pos + 4];           // 传输方向
        cfg.id_type = data[pos + 5];       // ID类型
        cfg.data_len = data[pos + 6];      // 数据长度编码
        cfg.fd_enable = data[pos + 7];     // CAN FD使能
        
        // 参数验证
        if (cfg.dir > 1 || cfg.id_type > 1 || cfg.fd_enable > 1) {
            LOG_WARNING(ErrorCode::ERR_BADDATA,
                        "Invalid CAN filter parameters at index %d: dir=%d, id_type=%d, fd_enable=%d",
                        i, cfg.dir, cfg.id_type, cfg.fd_enable);
            return false;
        }
        
        if (cfg.data_len > 15) {
            LOG_WARNING(ErrorCode::ERR_BADDATA,
                        "Invalid CAN data length code at index %d: %d (must be 0-15)", i, cfg.data_len);
            return false;
        }
        
        pos += 8;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE,
              "Parsed GET_CAN_FILTER_ACK: CAN%d with %d filters", can_hardlink, filter_count);
    
    return true;
}


// 获取CAN过滤器
bool ProtocolMessageBuilder::get_can_filter_sync(TcpServer* server, uint8_t can_hardlink, 
                                                 CanFilterConfig* filters, 
                                                 uint16_t& filter_count,
                                                 int timeout_ms) {
    // 参数检查
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }
    
    if (can_hardlink > 5) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid CAN hardlink: %d (must be 0-5)", can_hardlink);
        return false;
    }
    
    if (filters == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid filters pointer (nullptr)");
        return false;
    }
    
    // 构建 GET_CAN_FILTER 命令
    uint8_t cmd_buffer[4];
    int cmd_len = build_get_can_filter_cmd(can_hardlink, cmd_buffer, sizeof(cmd_buffer));
    
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build GET_CAN_FILTER command");
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_CAN_FILTER command for CAN%d: %d bytes", can_hardlink, cmd_len);
    
    // 发送命令并等待回复
    uint8_t response_buffer[512];  // 最多容纳 2 + 16*8 = 130 字节
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "GET_CAN_FILTER command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Received GET_CAN_FILTER_ACK response: %zu bytes", response_len);
    
    // 解析 MCU 返回的应答
    uint8_t response_hardlink = 0;
    if (!parse_get_can_filter_ack(response_buffer, (int)response_len, response_hardlink, filters, filter_count)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse GET_CAN_FILTER_ACK response");
        return false;
    }
    
    // 反馈查询是否成功
    LOG_INFO(ErrorCode::ERR_NONE,
             "GET_CAN_FILTER query successful: CAN%d has %d filters", can_hardlink, filter_count);
    
    return true;
}


// 构建MCU关机命令
int ProtocolMessageBuilder::build_shutdown_mcu_cmd(uint8_t* output, int output_max) {
    // 参数检查
    if (output == nullptr || output_max < 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Output buffer too small: need >= 1 bytes, got %d", output_max);
        return 0;
    }
    
    // 固定命令类型：0x0D (SHUTDOWN_MCU)
    output[0] = 0x0D;
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built SHUTDOWN_MCU command: 1 byte");
    
    return 1;
}


// 解析MCU关机应答
bool ProtocolMessageBuilder::parse_shutdown_mcu_ack(const uint8_t* data, int data_len) {
    // 最少需要 1 字节：应答命令ID(1)
    if (data == nullptr || data_len < 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SHUTDOWN_MCU_ACK data length: %d (expected >= 1)", data_len);
        return false;
    }
    
    // 验证应答命令ID
    if (data[0] != 0x8D) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SHUTDOWN_MCU_ACK response type: 0x%02X (expected 0x8D)", data[0]);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "SHUTDOWN_MCU command accepted by MCU (ACK: 0x8D)");
    return true;
}


// 关机MCU
bool ProtocolMessageBuilder::shutdown_mcu_sync(TcpServer* server, int timeout_ms) {
    // 参数检查
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }
    
    // 构建 SHUTDOWN_MCU 命令
    uint8_t cmd_buffer[4];
    int cmd_len = build_shutdown_mcu_cmd(cmd_buffer, sizeof(cmd_buffer));
    
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build SHUTDOWN_MCU command");
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built SHUTDOWN_MCU command: %d bytes", cmd_len);
    
    // 发送命令并等待回复
    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "SHUTDOWN_MCU command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Received SHUTDOWN_MCU_ACK response: %zu bytes", response_len);
    
    // 解析 MCU 返回的应答
    if (!parse_shutdown_mcu_ack(response_buffer, (int)response_len)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse SHUTDOWN_MCU_ACK response");
        return false;
    }
    
    // 反馈关机是否成功
    LOG_INFO(ErrorCode::ERR_NONE,
             "SHUTDOWN_MCU command sent successfully");
    
    return true;
}


// 构建MCU参数复位命令
int ProtocolMessageBuilder::build_reset_mcu_cmd(uint8_t* output, int output_max) {
    if (output == nullptr || output_max < 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Output buffer too small: need >= 1 bytes, got %d", output_max);
        return 0;
    }

    output[0] = 0x0E;  // RESET_MCU

    LOG_DEBUG(ErrorCode::ERR_NONE, "Built RESET_MCU command: 1 byte");
    return 1;
}


// 解析MCU参数复位应答
bool ProtocolMessageBuilder::parse_reset_mcu_ack(const uint8_t* data, int data_len) {
    if (data == nullptr || data_len < 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid RESET_MCU_ACK data length: %d (expected >= 1)", data_len);
        return false;
    }

    if (data[0] != 0x8E) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid RESET_MCU_ACK response type: 0x%02X (expected 0x8E)", data[0]);
        return false;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "RESET_MCU command accepted by MCU (ACK: 0x8E)");
    return true;
}


// MCU参数复位
bool ProtocolMessageBuilder::reset_mcu_sync(TcpServer* server, int timeout_ms) {
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }

    uint8_t cmd_buffer[4];
    int cmd_len = build_reset_mcu_cmd(cmd_buffer, sizeof(cmd_buffer));
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build RESET_MCU command");
        return false;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "Built RESET_MCU command: %d bytes", cmd_len);

    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "RESET_MCU command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "Received RESET_MCU_ACK response: %zu bytes", response_len);

    if (!parse_reset_mcu_ack(response_buffer, (int)response_len)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse RESET_MCU_ACK response");
        return false;
    }

    LOG_INFO(ErrorCode::ERR_NONE,
             "RESET_MCU command sent successfully");
    return true;
}


// 构建MCU自检命令
int ProtocolMessageBuilder::build_test_mcu_cmd(uint8_t* output, int output_max) {
    if (output == nullptr || output_max < 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Output buffer too small: need >= 1 bytes, got %d", output_max);
        return 0;
    }

    output[0] = 0x0F;  // TEST_MCU

    LOG_DEBUG(ErrorCode::ERR_NONE, "Built TEST_MCU command: 1 byte");
    return 1;
}


// 解析MCU自检应答
bool ProtocolMessageBuilder::parse_test_mcu_ack(const uint8_t* data, int data_len, uint8_t& test_result) {
    if (data == nullptr || data_len < 2) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TEST_MCU_ACK data length: %d (expected >= 2)", data_len);
        return false;
    }

    if (data[0] != 0x8F) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TEST_MCU_ACK response type: 0x%02X (expected 0x8F)", data[0]);
        return false;
    }

    test_result = data[1];

    if (test_result > 12) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Unexpected TEST_MCU result code: %u", test_result);
        // 仍返回true，但记录异常结果
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "TEST_MCU result code: %u", test_result);
    return true;
}


// MCU自检
bool ProtocolMessageBuilder::test_mcu_sync(TcpServer* server, uint8_t& test_result, int timeout_ms) {
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }

    uint8_t cmd_buffer[4];
    int cmd_len = build_test_mcu_cmd(cmd_buffer, sizeof(cmd_buffer));
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build TEST_MCU command");
        return false;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "Built TEST_MCU command: %d bytes", cmd_len);

    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "TEST_MCU command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "Received TEST_MCU_ACK response: %zu bytes", response_len);

    if (!parse_test_mcu_ack(response_buffer, (int)response_len, test_result)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse TEST_MCU_ACK response");
        return false;
    }

    LOG_INFO(ErrorCode::ERR_NONE,
             "TEST_MCU command completed with result code %u", test_result);
    return true;
}


// 构建SET_PPS_STATUS命令
int ProtocolMessageBuilder::build_set_pps_status_cmd(uint8_t pps_status, uint8_t* output, int output_max) {
    if (output == nullptr || output_max < 2) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Output buffer too small: need >= 2 bytes, got %d", output_max);
        return 0;
    }

    if (pps_status > 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid PPS status value: %u (expected 0 or 1)", pps_status);
        return 0;
    }

    output[0] = 0x10;       // SET_PPS_STATUS
    output[1] = pps_status; // PPS_STATUS

    LOG_DEBUG(ErrorCode::ERR_NONE,
              "Built SET_PPS_STATUS command: status=%u", pps_status);
    return 2;
}


// 解析SET_PPS_STATUS应答
bool ProtocolMessageBuilder::parse_set_pps_status_ack(const uint8_t* data, int data_len) {
    if (data == nullptr || data_len < 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SET_PPS_STATUS_ACK data length: %d (expected >= 1)", data_len);
        return false;
    }

    if (data[0] != 0x90) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SET_PPS_STATUS_ACK response type: 0x%02X (expected 0x90)", data[0]);
        return false;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "SET_PPS_STATUS command accepted by MCU (ACK: 0x90)");
    return true;
}


// 设置PPS状态
bool ProtocolMessageBuilder::set_pps_status_sync(TcpServer* server, uint8_t pps_status, int timeout_ms) {
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }

    uint8_t cmd_buffer[4];
    int cmd_len = build_set_pps_status_cmd(pps_status, cmd_buffer, sizeof(cmd_buffer));
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build SET_PPS_STATUS command");
        return false;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "Built SET_PPS_STATUS command: %d bytes", cmd_len);

    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "SET_PPS_STATUS command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "Received SET_PPS_STATUS_ACK response: %zu bytes", response_len);

    if (!parse_set_pps_status_ack(response_buffer, (int)response_len)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse SET_PPS_STATUS_ACK response");
        return false;
    }

    LOG_INFO(ErrorCode::ERR_NONE,
             "SET_PPS_STATUS command sent successfully (status=%u)", pps_status);
    return true;
}


// 构建GET_PPS_STATUS命令
int ProtocolMessageBuilder::build_get_pps_status_cmd(uint8_t* output, int output_max) {
    if (output == nullptr || output_max < 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Output buffer too small: need >= 1 bytes, got %d", output_max);
        return 0;
    }

    output[0] = 0x11;  // GET_PPS_STATUS
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_PPS_STATUS command: 1 byte");
    return 1;
}


// 解析GET_PPS_STATUS应答
bool ProtocolMessageBuilder::parse_get_pps_status_ack(const uint8_t* data, int data_len, uint8_t& pps_status) {
    if (data == nullptr || data_len < 2) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_PPS_STATUS_ACK data length: %d (expected >= 2)", data_len);
        return false;
    }

    if (data[0] != 0x91) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_PPS_STATUS_ACK response type: 0x%02X (expected 0x91)", data[0]);
        return false;
    }

    pps_status = data[1];

    if (pps_status > 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Unexpected PPS status value: %u", pps_status);
        // 仍然返回true，但提示异常
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "Parsed GET_PPS_STATUS_ACK: status=%u", pps_status);
    return true;
}


// 获取PPS状态
bool ProtocolMessageBuilder::get_pps_status_sync(TcpServer* server, uint8_t& pps_status, int timeout_ms) {
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }

    uint8_t cmd_buffer[4];
    int cmd_len = build_get_pps_status_cmd(cmd_buffer, sizeof(cmd_buffer));
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build GET_PPS_STATUS command");
        return false;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_PPS_STATUS command: %d bytes", cmd_len);

    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "GET_PPS_STATUS command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "Received GET_PPS_STATUS_ACK response: %zu bytes", response_len);

    if (!parse_get_pps_status_ack(response_buffer, (int)response_len, pps_status)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse GET_PPS_STATUS_ACK response");
        return false;
    }

    LOG_INFO(ErrorCode::ERR_NONE,
             "GET_PPS_STATUS query successful: status=%u", pps_status);
    return true;
}


// 构建设置IP地址和端口命令
int ProtocolMessageBuilder::build_set_ip_port_cmd(uint32_t target_ip, uint16_t target_port, uint32_t local_ip,
                                                   uint32_t local_mask, uint32_t local_gateway,
                                                   uint8_t* output, int output_max) {
    // 参数检查
    if (output == nullptr || output_max < 19) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Output buffer too small: need >= 19 bytes, got %d", output_max);
        return 0;
    }
    
    int pos = 0;
    
    // 固定命令类型：0x01 (SET_IP_PORT)
    output[pos++] = 0x01;
    
    // 目标IP (32位，大端序)
    output[pos++] = (uint8_t)((target_ip >> 24) & 0xFF);
    output[pos++] = (uint8_t)((target_ip >> 16) & 0xFF);
    output[pos++] = (uint8_t)((target_ip >> 8) & 0xFF);
    output[pos++] = (uint8_t)(target_ip & 0xFF);
    
    // 目标PORT (16位，大端序)
    output[pos++] = (uint8_t)((target_port >> 8) & 0xFF);
    output[pos++] = (uint8_t)(target_port & 0xFF);
    
    // 本机IP (32位，大端序)
    output[pos++] = (uint8_t)((local_ip >> 24) & 0xFF);
    output[pos++] = (uint8_t)((local_ip >> 16) & 0xFF);
    output[pos++] = (uint8_t)((local_ip >> 8) & 0xFF);
    output[pos++] = (uint8_t)(local_ip & 0xFF);
    
    // 本机MASK (32位，大端序)
    output[pos++] = (uint8_t)((local_mask >> 24) & 0xFF);
    output[pos++] = (uint8_t)((local_mask >> 16) & 0xFF);
    output[pos++] = (uint8_t)((local_mask >> 8) & 0xFF);
    output[pos++] = (uint8_t)(local_mask & 0xFF);
    
    // 本机网关 (32位，大端序)
    output[pos++] = (uint8_t)((local_gateway >> 24) & 0xFF);
    output[pos++] = (uint8_t)((local_gateway >> 16) & 0xFF);
    output[pos++] = (uint8_t)((local_gateway >> 8) & 0xFF);
    output[pos++] = (uint8_t)(local_gateway & 0xFF);
    
    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE,
              "Built SET_IP_PORT command: target_ip=0x%08X, target_port=%d, local_ip=0x%08X, local_mask=0x%08X, local_gateway=0x%08X",
              target_ip, target_port, local_ip, local_mask, local_gateway);
    
    return pos;
}


// 解析设置IP地址和端口应答
bool ProtocolMessageBuilder::parse_set_ip_port_ack(const uint8_t* data, int data_len) {
    // 最少需要 1 字节：应答命令ID(1)
    if (data == nullptr || data_len < 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SET_IP_PORT_ACK data length: %d (expected >= 1)", data_len);
        return false;
    }
    
    // 验证应答命令ID
    if (data[0] != 0x81) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SET_IP_PORT_ACK response type: 0x%02X (expected 0x81)", data[0]);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "SET_IP_PORT command accepted by MCU (ACK: 0x81)");
    return true;
}


// 设置IP地址和端口
bool ProtocolMessageBuilder::set_ip_port_sync(TcpServer* server, uint32_t target_ip, uint16_t target_port,
                                              uint32_t local_ip, uint32_t local_mask, uint32_t local_gateway,
                                              int timeout_ms) {
    // 参数检查
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }
    
    // 构建 SET_IP_PORT 命令
    uint8_t cmd_buffer[256];
    int cmd_len = build_set_ip_port_cmd(target_ip, target_port, local_ip, local_mask, local_gateway,
                                        cmd_buffer, sizeof(cmd_buffer));
    
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build SET_IP_PORT command");
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built SET_IP_PORT command: %d bytes", cmd_len);
    
    // 发送命令并等待回复
    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "SET_IP_PORT command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Received SET_IP_PORT ACK response: %zu bytes", response_len);
    
    // 解析 MCU 返回的应答
    if (!parse_set_ip_port_ack(response_buffer, (int)response_len)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse SET_IP_PORT ACK response");
        return false;
    }
    
    // 反馈配置是否成功
    LOG_INFO(ErrorCode::ERR_NONE,
             "SET_IP_PORT configured successfully: target_ip=0x%08X, target_port=%d, local_ip=0x%08X, local_mask=0x%08X, local_gateway=0x%08X",
             target_ip, target_port, local_ip, local_mask, local_gateway);
    
    return true;
}


// 构建获取IP地址和端口命令
int ProtocolMessageBuilder::build_get_ip_port_cmd(uint8_t* output, int output_max) {
    // 最少需要 1 字节：命令类型(1)
    if (output == nullptr || output_max < 1) {
        return 0;
    }
    
    int pos = 0;
    
    // 固定命令类型：0x02 (GET_IP_PORT)
    output[pos++] = 0x02;
    
    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_IP_PORT command: %d bytes", pos);
    
    return pos;
}


// 解析获取IP地址和端口应答
bool ProtocolMessageBuilder::parse_get_ip_port_ack(const uint8_t* data, int data_len, uint32_t& target_ip, uint16_t& target_port,
                                                    uint32_t& local_ip, uint32_t& local_mask, uint32_t& local_gateway) {
    // 最少需要 19 字节：应答命令ID(1) + 目标IP(4) + 目标PORT(2) + 本机IP(4) + 本机MASK(4) + 本机网关(4)
    if (data == nullptr || data_len < 19) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_IP_PORT_ACK data length: %d (expected >= 19)", data_len);
        return false;
    }
    
    // 验证应答命令ID
    if (data[0] != 0x82) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_IP_PORT_ACK response type: 0x%02X (expected 0x82)", data[0]);
        return false;
    }
    
    int pos = 1;
    
    // 目标IP (32位，大端序)
    target_ip = ((uint32_t)data[pos] << 24) |
                ((uint32_t)data[pos + 1] << 16) |
                ((uint32_t)data[pos + 2] << 8) |
                (uint32_t)data[pos + 3];
    pos += 4;
    
    // 目标PORT (16位，大端序)
    target_port = ((uint16_t)data[pos] << 8) | (uint16_t)data[pos + 1];
    pos += 2;
    
    // 本机IP (32位，大端序)
    local_ip = ((uint32_t)data[pos] << 24) |
               ((uint32_t)data[pos + 1] << 16) |
               ((uint32_t)data[pos + 2] << 8) |
               (uint32_t)data[pos + 3];
    pos += 4;
    
    // 本机MASK (32位，大端序)
    local_mask = ((uint32_t)data[pos] << 24) |
                 ((uint32_t)data[pos + 1] << 16) |
                 ((uint32_t)data[pos + 2] << 8) |
                 (uint32_t)data[pos + 3];
    pos += 4;
    
    // 本机网关 (32位，大端序)
    local_gateway = ((uint32_t)data[pos] << 24) |
                    ((uint32_t)data[pos + 1] << 16) |
                    ((uint32_t)data[pos + 2] << 8) |
                    (uint32_t)data[pos + 3];
    
    LOG_DEBUG(ErrorCode::ERR_NONE, 
              "GET_IP_PORT_ACK parsed: target_ip=0x%08X, target_port=%d, local_ip=0x%08X, local_mask=0x%08X, local_gateway=0x%08X",
              target_ip, target_port, local_ip, local_mask, local_gateway);
    
    return true;
}



// 获取IP地址和端口
bool ProtocolMessageBuilder::get_ip_port_sync(TcpServer* server, uint32_t& target_ip, uint16_t& target_port,
                                              uint32_t& local_ip, uint32_t& local_mask, uint32_t& local_gateway,
                                              int timeout_ms) {
    // 参数检查
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }
    
    // 构建 GET_IP_PORT 命令
    uint8_t cmd_buffer[256];
    int cmd_len = build_get_ip_port_cmd(cmd_buffer, sizeof(cmd_buffer));
    
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build GET_IP_PORT command");
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_IP_PORT command: %d bytes", cmd_len);
    
    // 发送命令并等待回复
    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "GET_IP_PORT command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Received GET_IP_PORT ACK response: %zu bytes", response_len);
    
    // 解析 MCU 返回的应答
    if (!parse_get_ip_port_ack(response_buffer, (int)response_len, target_ip, target_port,
                               local_ip, local_mask, local_gateway)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse GET_IP_PORT ACK response");
        return false;
    }
    
    // 反馈查询是否成功
    LOG_INFO(ErrorCode::ERR_NONE,
             "GET_IP_PORT query successful: target_ip=0x%08X, target_port=%d, local_ip=0x%08X, local_mask=0x%08X, local_gateway=0x%08X",
             target_ip, target_port, local_ip, local_mask, local_gateway);
    
    return true;
}


// 构建设置UART波特率命令
int ProtocolMessageBuilder::build_set_uart_baudrate_cmd(uint32_t com232_1, uint32_t com485_1, uint32_t soc_baud,
                                                         uint32_t com485_2, uint32_t com232_2, uint32_t com232_3,
                                                         uint32_t com232_4, uint32_t rtk_baud,
                                                         uint8_t* output, int output_max) {
    // 参数检查
    if (output == nullptr || output_max < 33) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Output buffer too small: need >= 33 bytes, got %d", output_max);
        return 0;
    }
    
    int pos = 0;
    
    // 固定命令类型：0x03 (SET_UART_BAUDRATE)
    output[pos++] = 0x03;
    
    // COM232_1 波特率 (32位，大端序)
    output[pos++] = (uint8_t)((com232_1 >> 24) & 0xFF);
    output[pos++] = (uint8_t)((com232_1 >> 16) & 0xFF);
    output[pos++] = (uint8_t)((com232_1 >> 8) & 0xFF);
    output[pos++] = (uint8_t)(com232_1 & 0xFF);
    
    // COM485_1 波特率 (32位，大端序)
    output[pos++] = (uint8_t)((com485_1 >> 24) & 0xFF);
    output[pos++] = (uint8_t)((com485_1 >> 16) & 0xFF);
    output[pos++] = (uint8_t)((com485_1 >> 8) & 0xFF);
    output[pos++] = (uint8_t)(com485_1 & 0xFF);
    
    // SOC 波特率 (32位，大端序，通常无效)
    output[pos++] = (uint8_t)((soc_baud >> 24) & 0xFF);
    output[pos++] = (uint8_t)((soc_baud >> 16) & 0xFF);
    output[pos++] = (uint8_t)((soc_baud >> 8) & 0xFF);
    output[pos++] = (uint8_t)(soc_baud & 0xFF);
    
    // COM485_2 波特率 (32位，大端序)
    output[pos++] = (uint8_t)((com485_2 >> 24) & 0xFF);
    output[pos++] = (uint8_t)((com485_2 >> 16) & 0xFF);
    output[pos++] = (uint8_t)((com485_2 >> 8) & 0xFF);
    output[pos++] = (uint8_t)(com485_2 & 0xFF);
    
    // COM232_2 波特率 (32位，大端序)
    output[pos++] = (uint8_t)((com232_2 >> 24) & 0xFF);
    output[pos++] = (uint8_t)((com232_2 >> 16) & 0xFF);
    output[pos++] = (uint8_t)((com232_2 >> 8) & 0xFF);
    output[pos++] = (uint8_t)(com232_2 & 0xFF);
    
    // COM232_3 波特率 (32位，大端序)
    output[pos++] = (uint8_t)((com232_3 >> 24) & 0xFF);
    output[pos++] = (uint8_t)((com232_3 >> 16) & 0xFF);
    output[pos++] = (uint8_t)((com232_3 >> 8) & 0xFF);
    output[pos++] = (uint8_t)(com232_3 & 0xFF);
    
    // COM232_4 波特率 (32位，大端序)
    output[pos++] = (uint8_t)((com232_4 >> 24) & 0xFF);
    output[pos++] = (uint8_t)((com232_4 >> 16) & 0xFF);
    output[pos++] = (uint8_t)((com232_4 >> 8) & 0xFF);
    output[pos++] = (uint8_t)(com232_4 & 0xFF);
    
    // RTK 波特率 (32位，大端序，通常无效)
    output[pos++] = (uint8_t)((rtk_baud >> 24) & 0xFF);
    output[pos++] = (uint8_t)((rtk_baud >> 16) & 0xFF);
    output[pos++] = (uint8_t)((rtk_baud >> 8) & 0xFF);
    output[pos++] = (uint8_t)(rtk_baud & 0xFF);
    
    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE,
              "Built SET_UART_BAUDRATE command: com232_1=%u, com485_1=%u, soc=%u, com485_2=%u, com232_2=%u, com232_3=%u, com232_4=%u, rtk=%u",
              (unsigned)com232_1, (unsigned)com485_1, (unsigned)soc_baud, (unsigned)com485_2,
              (unsigned)com232_2, (unsigned)com232_3, (unsigned)com232_4, (unsigned)rtk_baud);
    
    return pos;
}


// 解析设置UART波特率应答
bool ProtocolMessageBuilder::parse_set_uart_baudrate_ack(const uint8_t* data, int data_len) {
    // 最少需要 1 字节：应答命令ID(1)
    if (data == nullptr || data_len < 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SET_UART_BAUDRATE_ACK data length: %d (expected >= 1)", data_len);
        return false;
    }
    
    // 验证应答命令ID
    if (data[0] != 0x83) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SET_UART_BAUDRATE_ACK response type: 0x%02X (expected 0x83)", data[0]);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "SET_UART_BAUDRATE command accepted by MCU (ACK: 0x83)");
    return true;
}


// 设置UART波特率
bool ProtocolMessageBuilder::set_uart_baudrate_sync(TcpServer* server, uint32_t com232_1, uint32_t com485_1, uint32_t soc_baud,
                                                    uint32_t com485_2, uint32_t com232_2, uint32_t com232_3,
                                                    uint32_t com232_4, uint32_t rtk_baud,
                                                    int timeout_ms) {
    // 参数检查
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }
    
    // 构建 SET_UART_BAUDRATE 命令
    uint8_t cmd_buffer[256];
    int cmd_len = build_set_uart_baudrate_cmd(com232_1, com485_1, soc_baud, com485_2, com232_2, com232_3, com232_4, rtk_baud,
                                              cmd_buffer, sizeof(cmd_buffer));
    
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build SET_UART_BAUDRATE command");
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built SET_UART_BAUDRATE command: %d bytes", cmd_len);
    
    // 发送命令并等待回复
    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "SET_UART_BAUDRATE command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Received SET_UART_BAUDRATE ACK response: %zu bytes", response_len);
    
    // 解析 MCU 返回的应答
    if (!parse_set_uart_baudrate_ack(response_buffer, (int)response_len)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse SET_UART_BAUDRATE ACK response");
        return false;
    }
    
    // 反馈配置是否成功
    LOG_INFO(ErrorCode::ERR_NONE,
             "SET_UART_BAUDRATE configured successfully: com232_1=%u, com485_1=%u, soc=%u, com485_2=%u, com232_2=%u, com232_3=%u, com232_4=%u, rtk=%u",
             (unsigned)com232_1, (unsigned)com485_1, (unsigned)soc_baud, (unsigned)com485_2,
             (unsigned)com232_2, (unsigned)com232_3, (unsigned)com232_4, (unsigned)rtk_baud);
    
    return true;
}


// 构建获取UART波特率命令
int ProtocolMessageBuilder::build_get_uart_baudrate_cmd(uint8_t* output, int output_max) {
    // 最少需要 1 字节：命令类型(1)
    if (output == nullptr || output_max < 1) {
        return 0;
    }
    
    int pos = 0;
    
    // 固定命令类型：0x04 (GET_UART_BAUDRATE)
    output[pos++] = 0x04;
    
    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_UART_BAUDRATE command: %d bytes", pos);
    
    return pos;
}


// 解析获取UART波特率应答
bool ProtocolMessageBuilder::parse_get_uart_baudrate_ack(const uint8_t* data, int data_len, uint32_t& com232_1, uint32_t& com485_1, uint32_t& soc_baud,
                                                          uint32_t& com485_2, uint32_t& com232_2, uint32_t& com232_3,
                                                          uint32_t& com232_4, uint32_t& rtk_baud) {
    // 最少需要 33 字节：应答命令ID(1) + 8个波特率参数(32)
    if (data == nullptr || data_len < 33) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_UART_BAUDRATE_ACK data length: %d (expected >= 33)", data_len);
        return false;
    }
    
    // 验证应答命令ID
    if (data[0] != 0x84) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_UART_BAUDRATE_ACK response type: 0x%02X (expected 0x84)", data[0]);
        return false;
    }
    
    int pos = 1;
    
    // COM232_1 波特率 (32位，大端序)
    com232_1 = ((uint32_t)data[pos] << 24) | ((uint32_t)data[pos + 1] << 16) |
               ((uint32_t)data[pos + 2] << 8) | (uint32_t)data[pos + 3];
    pos += 4;
    
    // COM485_1 波特率 (32位，大端序)
    com485_1 = ((uint32_t)data[pos] << 24) | ((uint32_t)data[pos + 1] << 16) |
               ((uint32_t)data[pos + 2] << 8) | (uint32_t)data[pos + 3];
    pos += 4;
    
    // SOC 波特率 (32位，大端序)
    soc_baud = ((uint32_t)data[pos] << 24) | ((uint32_t)data[pos + 1] << 16) |
               ((uint32_t)data[pos + 2] << 8) | (uint32_t)data[pos + 3];
    pos += 4;
    
    // COM485_2 波特率 (32位，大端序)
    com485_2 = ((uint32_t)data[pos] << 24) | ((uint32_t)data[pos + 1] << 16) |
               ((uint32_t)data[pos + 2] << 8) | (uint32_t)data[pos + 3];
    pos += 4;
    
    // COM232_2 波特率 (32位，大端序)
    com232_2 = ((uint32_t)data[pos] << 24) | ((uint32_t)data[pos + 1] << 16) |
               ((uint32_t)data[pos + 2] << 8) | (uint32_t)data[pos + 3];
    pos += 4;
    
    // COM232_3 波特率 (32位，大端序)
    com232_3 = ((uint32_t)data[pos] << 24) | ((uint32_t)data[pos + 1] << 16) |
               ((uint32_t)data[pos + 2] << 8) | (uint32_t)data[pos + 3];
    pos += 4;
    
    // COM232_4 波特率 (32位，大端序)
    com232_4 = ((uint32_t)data[pos] << 24) | ((uint32_t)data[pos + 1] << 16) |
               ((uint32_t)data[pos + 2] << 8) | (uint32_t)data[pos + 3];
    pos += 4;
    
    // RTK 波特率 (32位，大端序)
    rtk_baud = ((uint32_t)data[pos] << 24) | ((uint32_t)data[pos + 1] << 16) |
               ((uint32_t)data[pos + 2] << 8) | (uint32_t)data[pos + 3];
    
    LOG_DEBUG(ErrorCode::ERR_NONE,
              "GET_UART_BAUDRATE_ACK parsed: com232_1=%u, com485_1=%u, soc=%u, com485_2=%u, com232_2=%u, com232_3=%u, com232_4=%u, rtk=%u",
              (unsigned)com232_1, (unsigned)com485_1, (unsigned)soc_baud, (unsigned)com485_2,
              (unsigned)com232_2, (unsigned)com232_3, (unsigned)com232_4, (unsigned)rtk_baud);
    
    return true;
}


// 获取UART波特率
bool ProtocolMessageBuilder::get_uart_baudrate_sync(TcpServer* server, uint32_t& com232_1, uint32_t& com485_1, uint32_t& soc_baud,
                                                    uint32_t& com485_2, uint32_t& com232_2, uint32_t& com232_3,
                                                    uint32_t& com232_4, uint32_t& rtk_baud,
                                                    int timeout_ms) {
    // 参数检查
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }
    
    // 构建 GET_UART_BAUDRATE 命令
    uint8_t cmd_buffer[256];
    int cmd_len = build_get_uart_baudrate_cmd(cmd_buffer, sizeof(cmd_buffer));
    
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build GET_UART_BAUDRATE command");
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_UART_BAUDRATE command: %d bytes", cmd_len);
    
    // 发送命令并等待回复
    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "GET_UART_BAUDRATE command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Received GET_UART_BAUDRATE ACK response: %zu bytes", response_len);
    
    // 解析 MCU 返回的应答
    if (!parse_get_uart_baudrate_ack(response_buffer, (int)response_len, com232_1, com485_1, soc_baud,
                                     com485_2, com232_2, com232_3, com232_4, rtk_baud)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse GET_UART_BAUDRATE ACK response");
        return false;
    }
    
    // 反馈查询是否成功
    LOG_INFO(ErrorCode::ERR_NONE,
             "GET_UART_BAUDRATE query successful: com232_1=%u, com485_1=%u, soc=%u, com485_2=%u, com232_2=%u, com232_3=%u, com232_4=%u, rtk=%u",
             (unsigned)com232_1, (unsigned)com485_1, (unsigned)soc_baud, (unsigned)com485_2,
             (unsigned)com232_2, (unsigned)com232_3, (unsigned)com232_4, (unsigned)rtk_baud);
    
    return true;
}


// 构建获取GPIO PIN状态命令
int ProtocolMessageBuilder::build_get_gpio_pin_cmd(uint8_t* output, int output_max) {
    // 最少需要 1 字节：命令类型(1)
    if (output == nullptr || output_max < 1) {
        return 0;
    }
    
    int pos = 0;
    
    // 固定命令类型：0x06 (GET_GPIO_PIN)
    output[pos++] = 0x06;
    
    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_GPIO_PIN command: %d bytes", pos);
    
    return pos;
}


// 解析获取GPIO PIN状态应答
bool ProtocolMessageBuilder::parse_get_gpio_pin_ack(const uint8_t* data, int data_len, uint8_t& gpio1_pin, uint8_t& gpio2_pin,
                                                     uint8_t& gpio3_pin, uint8_t& gpio4_pin, uint8_t& gpio1_pio, uint8_t& sys_pps) {
    // 最少需要 7 字节：应答命令ID(1) + 6个PIN状态(6)
    if (data == nullptr || data_len < 7) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_GPIO_PIN_ACK data length: %d (expected >= 7)", data_len);
        return false;
    }
    
    // 验证应答命令ID
    if (data[0] != 0x86) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_GPIO_PIN_ACK response type: 0x%02X (expected 0x86)", data[0]);
        return false;
    }
    
    int pos = 1;
    
    // MCU_GPIO1-PIN 状态
    gpio1_pin = data[pos++];
    
    // MCU_GPIO2-PIN 状态
    gpio2_pin = data[pos++];
    
    // MCU_GPIO3-PIN 状态
    gpio3_pin = data[pos++];
    
    // MCU_GPIO4-PIN 状态
    gpio4_pin = data[pos++];
    
    // MCU_GPIO1-PIO 状态
    gpio1_pio = data[pos++];
    
    // SYS_PPS-IN/OUT 状态
    sys_pps = data[pos++];
    
    LOG_DEBUG(ErrorCode::ERR_NONE,
              "GET_GPIO_PIN_ACK parsed: gpio1_pin=%d, gpio2_pin=%d, gpio3_pin=%d, gpio4_pin=%d, gpio1_pio=%d, sys_pps=%d",
              gpio1_pin, gpio2_pin, gpio3_pin, gpio4_pin, gpio1_pio, sys_pps);
    
    return true;
}


// 获取GPIO PIN状态
bool ProtocolMessageBuilder::get_gpio_pin_sync(TcpServer* server, uint8_t& gpio1_pin, uint8_t& gpio2_pin,
                                               uint8_t& gpio3_pin, uint8_t& gpio4_pin, uint8_t& gpio1_pio, uint8_t& sys_pps,
                                               int timeout_ms) {
    // 参数检查
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }
    
    // 构建 GET_GPIO_PIN 命令
    uint8_t cmd_buffer[256];
    int cmd_len = build_get_gpio_pin_cmd(cmd_buffer, sizeof(cmd_buffer));
    
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build GET_GPIO_PIN command");
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_GPIO_PIN command: %d bytes", cmd_len);
    
    // 发送命令并等待回复
    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "GET_GPIO_PIN command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Received GET_GPIO_PIN ACK response: %zu bytes", response_len);
    
    // 解析 MCU 返回的应答
    if (!parse_get_gpio_pin_ack(response_buffer, (int)response_len, gpio1_pin, gpio2_pin,
                                gpio3_pin, gpio4_pin, gpio1_pio, sys_pps)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse GET_GPIO_PIN ACK response");
        return false;
    }
    
    // 反馈查询是否成功
    LOG_INFO(ErrorCode::ERR_NONE,
             "GET_GPIO_PIN query successful: gpio1_pin=%d, gpio2_pin=%d, gpio3_pin=%d, gpio4_pin=%d, gpio1_pio=%d, sys_pps=%d",
             gpio1_pin, gpio2_pin, gpio3_pin, gpio4_pin, gpio1_pio, sys_pps);
    
    return true;
}


// 构建设置LED状态命令
int ProtocolMessageBuilder::build_set_led_status_cmd(uint8_t sys_led, uint8_t rtk_led, uint8_t led_4g,
                                                      uint8_t* output, int output_max) {
    // 参数检查
    if (output == nullptr || output_max < 4) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Output buffer too small: need >= 4 bytes, got %d", output_max);
        return 0;
    }
    
    // 参数验证：LED状态只能是 0, 1, 2
    if (sys_led > 2 || rtk_led > 2 || led_4g > 2) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid LED status: sys_led=%d, rtk_led=%d, led_4g=%d (must be 0-2)",
                    sys_led, rtk_led, led_4g);
        return 0;
    }
    
    int pos = 0;
    
    // 固定命令类型：0x07 (SET_LED_STATUS)
    output[pos++] = 0x07;
    
    // SYS_LED 状态 (0=灭, 1=常亮, 2=闪烁)
    output[pos++] = sys_led;
    
    // RTK_LED 状态 (0=灭, 1=常亮, 2=闪烁)
    output[pos++] = rtk_led;
    
    // 4G_LED 状态 (0=灭, 1=常亮, 2=闪烁)
    output[pos++] = led_4g;
    
    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE,
              "Built SET_LED_STATUS command: sys_led=%d, rtk_led=%d, led_4g=%d",
              sys_led, rtk_led, led_4g);
    
    return pos;
}


// 解析设置LED状态应答
bool ProtocolMessageBuilder::parse_set_led_status_ack(const uint8_t* data, int data_len) {
    // 最少需要 1 字节：应答命令ID(1)
    if (data == nullptr || data_len < 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SET_LED_STATUS_ACK data length: %d (expected >= 1)", data_len);
        return false;
    }
    
    // 验证应答命令ID
    if (data[0] != 0x87) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SET_LED_STATUS_ACK response type: 0x%02X (expected 0x87)", data[0]);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "SET_LED_STATUS command accepted by MCU (ACK: 0x87)");
    return true;
}


// 设置LED状态
bool ProtocolMessageBuilder::set_led_status_sync(TcpServer* server, uint8_t sys_led, uint8_t rtk_led, uint8_t led_4g,
                                                 int timeout_ms) {
    // 参数检查
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }
    
    // 构建 SET_LED_STATUS 命令
    uint8_t cmd_buffer[256];
    int cmd_len = build_set_led_status_cmd(sys_led, rtk_led, led_4g,
                                          cmd_buffer, sizeof(cmd_buffer));
    
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build SET_LED_STATUS command");
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built SET_LED_STATUS command: %d bytes", cmd_len);
    
    // 发送命令并等待回复
    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "SET_LED_STATUS command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Received SET_LED_STATUS ACK response: %zu bytes", response_len);
    
    // 解析 MCU 返回的应答
    if (!parse_set_led_status_ack(response_buffer, (int)response_len)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse SET_LED_STATUS ACK response");
        return false;
    }
    
    // 反馈设置是否成功
    LOG_INFO(ErrorCode::ERR_NONE,
             "SET_LED_STATUS configured successfully: sys_led=%d, rtk_led=%d, led_4g=%d",
             sys_led, rtk_led, led_4g);
    
    return true;
}


// 构建获取LED状态命令
int ProtocolMessageBuilder::build_get_led_status_cmd(uint8_t* output, int output_max) {
    // 最少需要 1 字节：命令类型(1)
    if (output == nullptr || output_max < 1) {
        return 0;
    }
    
    int pos = 0;
    
    // 固定命令类型：0x08 (GET_LED_STATUS)
    output[pos++] = 0x08;
    
    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_LED_STATUS command: %d bytes", pos);
    
    return pos;
}


// 解析获取LED状态应答
bool ProtocolMessageBuilder::parse_get_led_status_ack(const uint8_t* data, int data_len, uint8_t& sys_led, uint8_t& rtk_led, uint8_t& led_4g) {
    // 最少需要 4 字节：应答命令ID(1) + 3个LED状态(3)
    if (data == nullptr || data_len < 4) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_LED_STATUS_ACK data length: %d (expected >= 4)", data_len);
        return false;
    }
    
    // 验证应答命令ID
    if (data[0] != 0x88) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_LED_STATUS_ACK response type: 0x%02X (expected 0x88)", data[0]);
        return false;
    }
    
    int pos = 1;
    
    // SYS_LED 状态
    sys_led = data[pos++];
    
    // RTK_LED 状态
    rtk_led = data[pos++];
    
    // 4G_LED 状态
    led_4g = data[pos++];
    
    LOG_DEBUG(ErrorCode::ERR_NONE,
              "GET_LED_STATUS_ACK parsed: sys_led=%d, rtk_led=%d, led_4g=%d",
              sys_led, rtk_led, led_4g);
    
    return true;
}


// 获取LED状态
bool ProtocolMessageBuilder::get_led_status_sync(TcpServer* server, uint8_t& sys_led, uint8_t& rtk_led, uint8_t& led_4g,
                                                 int timeout_ms) {
    // 参数检查
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }
    
    // 构建 GET_LED_STATUS 命令
    uint8_t cmd_buffer[256];
    int cmd_len = build_get_led_status_cmd(cmd_buffer, sizeof(cmd_buffer));
    
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build GET_LED_STATUS command");
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_LED_STATUS command: %d bytes", cmd_len);
    
    // 发送命令并等待回复
    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "GET_LED_STATUS command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Received GET_LED_STATUS ACK response: %zu bytes", response_len);
    
    // 解析 MCU 返回的应答
    if (!parse_get_led_status_ack(response_buffer, (int)response_len, sys_led, rtk_led, led_4g)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse GET_LED_STATUS ACK response");
        return false;
    }
    
    // 反馈查询是否成功
    LOG_INFO(ErrorCode::ERR_NONE,
             "GET_LED_STATUS query successful: sys_led=%d, rtk_led=%d, led_4g=%d",
             sys_led, rtk_led, led_4g);
    
    return true;
}


// 构建设置CAN波特率命令
int ProtocolMessageBuilder::build_set_can_baudrate_cmd(uint8_t can0_baud, uint8_t can1_baud, uint8_t can2_baud,
                                                        uint8_t can3_baud, uint8_t can4_baud, uint8_t can5_baud,
                                                        uint8_t* output, int output_max) {
    // 参数检查
    if (output == nullptr || output_max < 7) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Output buffer too small: need >= 7 bytes, got %d", output_max);
        return 0;
    }
    
    // 参数验证：波特率值只能是 0, 1, 2
    if (can0_baud > 2 || can1_baud > 2 || can2_baud > 2 || 
        can3_baud > 2 || can4_baud > 2 || can5_baud > 2) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid CAN baudrate: can0=%d, can1=%d, can2=%d, can3=%d, can4=%d, can5=%d (must be 0-2)",
                    can0_baud, can1_baud, can2_baud, can3_baud, can4_baud, can5_baud);
        return 0;
    }
    
    int pos = 0;
    
    // 固定命令类型：0x09 (SET_CAN_BAUDRATE)
    output[pos++] = 0x09;
    
    // CAN0 波特率 (0=500K, 1=250K, 2=1000K)
    output[pos++] = can0_baud;
    
    // CAN1 波特率 (0=500K, 1=250K, 2=1000K)
    output[pos++] = can1_baud;
    
    // CAN2 波特率 (0=500K, 1=250K, 2=1000K)
    output[pos++] = can2_baud;
    
    // CAN3 波特率 (0=500K, 1=250K, 2=1000K)
    output[pos++] = can3_baud;
    
    // CAN4 波特率 (0=500K, 1=250K, 2=1000K)
    output[pos++] = can4_baud;
    
    // CAN5 波特率 (0=500K, 1=250K, 2=1000K)
    output[pos++] = can5_baud;
    
    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE,
              "Built SET_CAN_BAUDRATE command: can0=%d, can1=%d, can2=%d, can3=%d, can4=%d, can5=%d",
              can0_baud, can1_baud, can2_baud, can3_baud, can4_baud, can5_baud);
    
    return pos;
}


// 解析设置CAN波特率应答
bool ProtocolMessageBuilder::parse_set_can_baudrate_ack(const uint8_t* data, int data_len) {
    // 最少需要 1 字节：应答命令ID(1)
    if (data == nullptr || data_len < 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SET_CAN_BAUDRATE_ACK data length: %d (expected >= 1)", data_len);
        return false;
    }
    
    // 验证应答命令ID
    if (data[0] != 0x89) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid SET_CAN_BAUDRATE_ACK response type: 0x%02X (expected 0x89)", data[0]);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "SET_CAN_BAUDRATE command accepted by MCU (ACK: 0x89)");
    return true;
}


// 设置CAN波特率
bool ProtocolMessageBuilder::set_can_baudrate_sync(TcpServer* server, uint8_t can0_baud, uint8_t can1_baud, uint8_t can2_baud,
                                                   uint8_t can3_baud, uint8_t can4_baud, uint8_t can5_baud,
                                                   int timeout_ms) {
    // 参数检查
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }
    
    // 构建 SET_CAN_BAUDRATE 命令
    uint8_t cmd_buffer[256];
    int cmd_len = build_set_can_baudrate_cmd(can0_baud, can1_baud, can2_baud, can3_baud, can4_baud, can5_baud,
                                            cmd_buffer, sizeof(cmd_buffer));
    
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build SET_CAN_BAUDRATE command");
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built SET_CAN_BAUDRATE command: %d bytes", cmd_len);
    
    // 发送命令并等待回复
    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "SET_CAN_BAUDRATE command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Received SET_CAN_BAUDRATE ACK response: %zu bytes", response_len);
    
    // 解析 MCU 返回的应答
    if (!parse_set_can_baudrate_ack(response_buffer, (int)response_len)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse SET_CAN_BAUDRATE ACK response");
        return false;
    }
    
    // 反馈设置是否成功
    LOG_INFO(ErrorCode::ERR_NONE,
             "SET_CAN_BAUDRATE configured successfully: can0=%d, can1=%d, can2=%d, can3=%d, can4=%d, can5=%d",
             can0_baud, can1_baud, can2_baud, can3_baud, can4_baud, can5_baud);
    
    return true;
}


// 构建获取CAN波特率命令
int ProtocolMessageBuilder::build_get_can_baudrate_cmd(uint8_t* output, int output_max) {
    // 最少需要 1 字节：命令类型(1)
    if (output == nullptr || output_max < 1) {
        return 0;
    }
    
    int pos = 0;
    
    // 固定命令类型：0x0A (GET_CAN_BAUDRATE)
    output[pos++] = 0x0A;
    
    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_CAN_BAUDRATE command: %d bytes", pos);
    
    return pos;
}


// 解析获取CAN波特率应答
bool ProtocolMessageBuilder::parse_get_can_baudrate_ack(const uint8_t* data, int data_len, uint8_t& can0_baud, uint8_t& can1_baud,
                                                         uint8_t& can2_baud, uint8_t& can3_baud, uint8_t& can4_baud, uint8_t& can5_baud) {
    // 最少需要 7 字节：应答命令ID(1) + 6个CAN波特率(6)
    if (data == nullptr || data_len < 7) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_CAN_BAUDRATE_ACK data length: %d (expected >= 7)", data_len);
        return false;
    }
    
    // 验证应答命令ID
    if (data[0] != 0x8A) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid GET_CAN_BAUDRATE_ACK response type: 0x%02X (expected 0x8A)", data[0]);
        return false;
    }
    
    int pos = 1;
    
    // CAN0 波特率 (0=500K, 1=250K, 2=1000K)
    can0_baud = data[pos++];
    
    // CAN1 波特率 (0=500K, 1=250K, 2=1000K)
    can1_baud = data[pos++];
    
    // CAN2 波特率 (0=500K, 1=250K, 2=1000K)
    can2_baud = data[pos++];
    
    // CAN3 波特率 (0=500K, 1=250K, 2=1000K)
    can3_baud = data[pos++];
    
    // CAN4 波特率 (0=500K, 1=250K, 2=1000K)
    can4_baud = data[pos++];
    
    // CAN5 波特率 (0=500K, 1=250K, 2=1000K)
    can5_baud = data[pos++];
    
    LOG_DEBUG(ErrorCode::ERR_NONE,
              "GET_CAN_BAUDRATE_ACK parsed: can0=%d, can1=%d, can2=%d, can3=%d, can4=%d, can5=%d",
              can0_baud, can1_baud, can2_baud, can3_baud, can4_baud, can5_baud);
    
    return true;
}


// 获取CAN波特率
bool ProtocolMessageBuilder::get_can_baudrate_sync(TcpServer* server, uint8_t& can0_baud, uint8_t& can1_baud, uint8_t& can2_baud,
                                                   uint8_t& can3_baud, uint8_t& can4_baud, uint8_t& can5_baud,
                                                   int timeout_ms) {
    // 参数检查
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }
    
    // 构建 GET_CAN_BAUDRATE 命令
    uint8_t cmd_buffer[256];
    int cmd_len = build_get_can_baudrate_cmd(cmd_buffer, sizeof(cmd_buffer));
    
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build GET_CAN_BAUDRATE command");
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Built GET_CAN_BAUDRATE command: %d bytes", cmd_len);
    
    // 发送命令并等待回复
    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "GET_CAN_BAUDRATE command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }
    
    LOG_DEBUG(ErrorCode::ERR_NONE, "Received GET_CAN_BAUDRATE ACK response: %zu bytes", response_len);
    
    // 解析 MCU 返回的应答
    if (!parse_get_can_baudrate_ack(response_buffer, (int)response_len, can0_baud, can1_baud, can2_baud,
                                    can3_baud, can4_baud, can5_baud)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse GET_CAN_BAUDRATE ACK response");
        return false;
    }
    
    // 反馈查询是否成功
    LOG_INFO(ErrorCode::ERR_NONE,
             "GET_CAN_BAUDRATE query successful: can0=%d, can1=%d, can2=%d, can3=%d, can4=%d, can5=%d",
             can0_baud, can1_baud, can2_baud, can3_baud, can4_baud, can5_baud);
    
    return true;
}


int ProtocolMessageBuilder::build_query_update_partition_cmd(uint8_t* output, int output_max) {
    if (output == nullptr || output_max < 1) {
        return 0;
    }

    int pos = 0;
    output[pos++] = 0x50;

    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "Built QUERY_UPDATE_PARTITION command: %d bytes", pos);
    return pos;
}


bool ProtocolMessageBuilder::parse_query_update_partition_ack(const uint8_t* data, int data_len, uint8_t& update_partition) {
    if (data == nullptr || data_len < 2) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid QUERY_UPDATE_PARTITION_ACK data length: %d (expected >= 2)", data_len);
        return false;
    }

    if (data[0] != 0xD0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid QUERY_UPDATE_PARTITION_ACK response type: 0x%02X (expected 0xD0)", data[0]);
        return false;
    }

    update_partition = data[1];
    LOG_DEBUG(ErrorCode::ERR_NONE,
              "QUERY_UPDATE_PARTITION_ACK parsed: update_partition=0x%02X", update_partition);
    return true;
}


bool ProtocolMessageBuilder::query_update_partition_sync(TcpServer* server, uint8_t& update_partition, int timeout_ms) {
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }

    uint8_t cmd_buffer[256];
    int cmd_len = build_query_update_partition_cmd(cmd_buffer, sizeof(cmd_buffer));
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build QUERY_UPDATE_PARTITION command");
        return false;
    }

    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "QUERY_UPDATE_PARTITION command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }

    if (!parse_query_update_partition_ack(response_buffer, (int)response_len, update_partition)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse QUERY_UPDATE_PARTITION ACK response");
        return false;
    }

    LOG_INFO(ErrorCode::ERR_NONE,
             "QUERY_UPDATE_PARTITION completed successfully: update_partition=0x%02X", update_partition);
    return true;
}


int ProtocolMessageBuilder::build_enter_update_state_cmd(uint8_t update_partition, uint32_t total_size,
                                                         uint8_t* output, int output_max) {
    if (output == nullptr || output_max < 6) {
        return 0;
    }

    int pos = 0;
    output[pos++] = 0x51;
    output[pos++] = update_partition;
    output[pos++] = (total_size >> 24) & 0xFF;
    output[pos++] = (total_size >> 16) & 0xFF;
    output[pos++] = (total_size >> 8) & 0xFF;
    output[pos++] = total_size & 0xFF;

    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE,
              "Built ENTER_UPDATE_STATE command: partition=0x%02X, total_size=%u",
              update_partition, total_size);
    return pos;
}


bool ProtocolMessageBuilder::parse_enter_update_state_ack(const uint8_t* data, int data_len) {
    if (data == nullptr || data_len < 1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid ENTER_UPDATE_STATE_ACK data length: %d (expected >= 1)", data_len);
        return false;
    }

    if (data[0] != 0xD1) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid ENTER_UPDATE_STATE_ACK response type: 0x%02X (expected 0xD1)", data[0]);
        return false;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "ENTER_UPDATE_STATE command accepted by MCU (ACK: 0xD1)");
    return true;
}


bool ProtocolMessageBuilder::enter_update_state_sync(TcpServer* server, uint8_t update_partition, uint32_t total_size,
                                                     int timeout_ms) {
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }

    uint8_t cmd_buffer[256];
    int cmd_len = build_enter_update_state_cmd(update_partition, total_size, cmd_buffer, sizeof(cmd_buffer));
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build ENTER_UPDATE_STATE command");
        return false;
    }

    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "ENTER_UPDATE_STATE command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }

    if (!parse_enter_update_state_ack(response_buffer, (int)response_len)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse ENTER_UPDATE_STATE ACK response");
        return false;
    }

    LOG_INFO(ErrorCode::ERR_NONE,
             "ENTER_UPDATE_STATE completed successfully: partition=0x%02X, total_size=%u",
             update_partition, total_size);
    return true;
}


int ProtocolMessageBuilder::build_erase_flash_cmd(uint8_t* output, int output_max) {
    if (output == nullptr || output_max < 1) {
        return 0;
    }

    int pos = 0;
    output[pos++] = 0x52;

    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "Built ERASE_FLASH command: %d bytes", pos);
    return pos;
}


bool ProtocolMessageBuilder::parse_erase_flash_ack(const uint8_t* data, int data_len, uint8_t& error) {
    if (data == nullptr || data_len < 2) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid ERASE_FLASH_ACK data length: %d (expected >= 2)", data_len);
        return false;
    }

    if (data[0] != 0xD2) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid ERASE_FLASH_ACK response type: 0x%02X (expected 0xD2)", data[0]);
        return false;
    }

    error = data[1];
    LOG_DEBUG(ErrorCode::ERR_NONE, "ERASE_FLASH_ACK parsed: error=%u", error);
    return true;
}


bool ProtocolMessageBuilder::erase_flash_sync(TcpServer* server, uint8_t& error, int timeout_ms) {
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }

    uint8_t cmd_buffer[256];
    int cmd_len = build_erase_flash_cmd(cmd_buffer, sizeof(cmd_buffer));
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build ERASE_FLASH command");
        return false;
    }

    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "ERASE_FLASH command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }

    if (!parse_erase_flash_ack(response_buffer, (int)response_len, error)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse ERASE_FLASH ACK response");
        return false;
    }

    LOG_INFO(ErrorCode::ERR_NONE, "ERASE_FLASH completed: error=%u", error);
    return true;
}


int ProtocolMessageBuilder::build_write_update_data_cmd(uint32_t update_addr, const uint8_t* update_data,
                                                        uint16_t update_data_size, uint8_t* output, int output_max) {
    if (output == nullptr) {
        return 0;
    }

    if (update_data_size > 1024) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid update data size: %u (max 1024)", update_data_size);
        return 0;
    }

    if (update_data_size > 0 && update_data == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid update data pointer (nullptr)");
        return 0;
    }

    int required_size = 1 + 4 + 2 + update_data_size;
    if (output_max < required_size) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Output buffer too small: need >= %d bytes, got %d", required_size, output_max);
        return 0;
    }

    int pos = 0;
    output[pos++] = 0x53;
    output[pos++] = (update_addr >> 24) & 0xFF;
    output[pos++] = (update_addr >> 16) & 0xFF;
    output[pos++] = (update_addr >> 8) & 0xFF;
    output[pos++] = update_addr & 0xFF;
    output[pos++] = (update_data_size >> 8) & 0xFF;
    output[pos++] = update_data_size & 0xFF;

    if (update_data_size > 0) {
        std::memcpy(output + pos, update_data, update_data_size);
        pos += update_data_size;
    }

    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE,
              "Built WRITE_UPDATE_DATA command: addr=0x%08X, size=%u, total=%d bytes",
              update_addr, update_data_size, pos);
    return pos;
}


bool ProtocolMessageBuilder::parse_write_update_data_ack(const uint8_t* data, int data_len, uint8_t& error) {
    if (data == nullptr || data_len < 2) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid WRITE_UPDATE_DATA_ACK data length: %d (expected >= 2)", data_len);
        return false;
    }

    if (data[0] != 0xD3) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid WRITE_UPDATE_DATA_ACK response type: 0x%02X (expected 0xD3)", data[0]);
        return false;
    }

    error = data[1];
    LOG_DEBUG(ErrorCode::ERR_NONE, "WRITE_UPDATE_DATA_ACK parsed: error=%u", error);
    return true;
}


bool ProtocolMessageBuilder::write_update_data_sync(TcpServer* server, uint32_t update_addr,
                                                    const uint8_t* update_data, uint16_t update_data_size,
                                                    uint8_t& error, int timeout_ms) {
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }

    uint8_t cmd_buffer[MAX_SEND_SIZE + 8];
    int cmd_len = build_write_update_data_cmd(update_addr, update_data, update_data_size,
                                              cmd_buffer, sizeof(cmd_buffer));
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build WRITE_UPDATE_DATA command");
        return false;
    }

    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "WRITE_UPDATE_DATA command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }

    if (!parse_write_update_data_ack(response_buffer, (int)response_len, error)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse WRITE_UPDATE_DATA ACK response");
        return false;
    }

    LOG_INFO(ErrorCode::ERR_NONE,
             "WRITE_UPDATE_DATA completed: addr=0x%08X, size=%u, error=%u",
             update_addr, update_data_size, error);
    return true;
}


int ProtocolMessageBuilder::build_finish_update_cmd(uint8_t* output, int output_max) {
    if (output == nullptr || output_max < 1) {
        return 0;
    }

    int pos = 0;
    output[pos++] = 0x54;

    if (pos > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Payload too large: %d bytes", pos);
        return 0;
    }

    LOG_DEBUG(ErrorCode::ERR_NONE, "Built FINISH_UPDATE command: %d bytes", pos);
    return pos;
}


bool ProtocolMessageBuilder::parse_finish_update_ack(const uint8_t* data, int data_len, uint8_t& error) {
    if (data == nullptr || data_len < 2) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid FINISH_UPDATE_ACK data length: %d (expected >= 2)", data_len);
        return false;
    }

    if (data[0] != 0xD4) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid FINISH_UPDATE_ACK response type: 0x%02X (expected 0xD4)", data[0]);
        return false;
    }

    error = data[1];
    LOG_DEBUG(ErrorCode::ERR_NONE, "FINISH_UPDATE_ACK parsed: error=%u", error);
    return true;
}


bool ProtocolMessageBuilder::finish_update_sync(TcpServer* server, uint8_t& error, int timeout_ms) {
    if (server == nullptr) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Invalid TcpServer pointer (nullptr)");
        return false;
    }

    uint8_t cmd_buffer[256];
    int cmd_len = build_finish_update_cmd(cmd_buffer, sizeof(cmd_buffer));
    if (cmd_len <= 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to build FINISH_UPDATE command");
        return false;
    }

    uint8_t response_buffer[256];
    size_t response_len = server->cxzl_sendto_mcu_sync(McuDevice::COMMAND,
                                                       cmd_buffer, cmd_len,
                                                       response_buffer, sizeof(response_buffer),
                                                       timeout_ms);
    if (response_len == 0) {
        LOG_WARNING(ErrorCode::ERR_TIMEOUT,
                    "FINISH_UPDATE command timeout or failed (timeout_ms=%d)", timeout_ms);
        return false;
    }

    if (!parse_finish_update_ack(response_buffer, (int)response_len, error)) {
        LOG_WARNING(ErrorCode::ERR_BADDATA,
                    "Failed to parse FINISH_UPDATE ACK response");
        return false;
    }

    LOG_INFO(ErrorCode::ERR_NONE, "FINISH_UPDATE completed: error=%u", error);
    return true;
}

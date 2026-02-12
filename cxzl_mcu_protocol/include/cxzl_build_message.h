#ifndef CXZL_BUILD_MESSAGE_H
#define CXZL_BUILD_MESSAGE_H

#pragma once
#include <cstdint>
#include <vector>
#include <functional>

// 前向声明
class TcpServer;


/*主要函数查找索引
build_can_frame                     CAN帧构建辅助函数
get_mcu_ver_sync                    获取 MCU 版本号便捷接口
set_ip_port_sync                    IP地址和端口配置便捷接口
get_ip_port_sync	                IP地址和端口查询便捷接口
set_uart_baudrate_sync              UART波特率配置便捷接口
get_uart_baudrate_sync              UART 波特率查询便捷接口
set_gpio_pout_sync                  GPIO引脚输出控制便捷接口
get_gpio_pin_sync                   GPIO PIN 状态查询便捷接口
set_led_status_sync                 LED状态设置便捷接口
get_led_status_sync                 LED状态查询便捷接口
set_can_baudrate_sync               CAN 波特率配置便捷接口
get_can_baudrate_sync               CAN 波特率查询便捷接口
set_can_filter_sync                 CAN 过滤器配置便捷接口
get_can_filter_sync                 CAN 过滤器查询便捷接口
shutdown_mcu_sync                   MCU 关机便捷接口
reset_mcu_sync                      MCU 参数复位便捷接口
test_mcu_sync                       MCU 自检便捷接口
set_pps_status_sync                 PPS 状态设置便捷接口
get_pps_status_sync                 获取PPS状态便捷接口
query_update_partition_sync         查询当前APP地址便捷接口
enter_update_state_sync             进入升级状态便捷接口
erase_flash_sync                    擦除flash便捷接口
write_update_data_sync              发送升级数据便捷接口
finish_update_sync                  发送升级完成便捷接口
*/


/**
 * @class ProtocolMessageBuilder
 * @brief 协议消息编码和组包的通用处理类
 * 
 * 该类负责：
 * - 各种协议消息帧（CAN、自定义帧等）的构建和编码
 * - 协议指令的生成（如CAN过滤器指令）
 * - 消息格式的处理和打包
 */
class ProtocolMessageBuilder {
public:
    ProtocolMessageBuilder() = default;
    ~ProtocolMessageBuilder() = default;

    /**
     * @brief CAN 帧构建辅助函数
     * 
     * @param is_extended    true 为扩展帧，false 为标准帧
     * @param is_remote      true 为远程帧，false 为数据帧
     * @param can_id         CAN ID
     * @param data           CAN 数据指针（可为 nullptr）
     * @param len            数据长度（标准帧 0-8，扩展帧 0-64）
     * @param output         输出缓冲区
     * @param output_max     输出缓冲区最大大小
     * 
     * @return               实际构建的帧大小（字节数），0 表示失败
     */
    int build_can_frame(bool is_extended, bool is_remote, uint32_t can_id,
                        const uint8_t* data, int len, uint8_t* output, int output_max);



    /**
     * @brief 获取 MCU 版本号命令生成器
     * 
     * 根据MCU协议生成获取MCU版本号的命令。该命令应通过 McuDevice::COMMAND 发送。
     * 
     * 协议格式（1字节）：
     * ```
     * [0]   = 0x00 (GET_MCU_VER 命令类型，无数据段)
     * ```
     * 
     * @param output          输出缓冲区（至少1字节）
     * @param output_max      输出缓冲区最大大小
     * 
     * @return                成功返回1（指令长度），失败返回0
     */
    int build_get_mcu_ver_cmd(uint8_t* output, int output_max);

    /**
     * @brief GET_MCU_VER 应答解析函数
     *
     * 根据MCU返回的GET_MCU_VER_ACK应答数据提取MCU版本号。
     *
     * 协议格式（2字节）：
     * ```
     * [0]   = 0x80 (GET_MCU_VER_ACK 应答命令ID)
     * [1]   = MCU主版本号
     * [2]   = MCU 次版本号
     * [3]   = MCU 修订版本号
     * ```
     * @param data            应答数据缓冲区（至少2字节）
     * @param data_len        应答数据长度
     * @param major_version   输出参数：MCU 主版本号
     * @param minor_version   输出参数：MCU 次版本号
     * @param patch_version   输出参数：MCU 修订版本号
     *
     * @return                成功返回true（解析成功），失败返回false
     */
    bool parse_get_mcu_ver_ack(const uint8_t *data, int data_len, uint8_t &major_version,
                               uint8_t &minor_version,
                               uint8_t &patch_version);

    /**
     * @brief 获取 MCU 版本号便捷接口
     *
     * 这是一个高级便捷接口，一次性完成以下操作：
     * 1. 构建 GET_MCU_VER 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的版本号
     * 4. 反馈获取是否成功
     *
     * 协议流程：
     * - 发送：GET_MCU_VER (0x00) 命令
     * - 接收：GET_MCU_VER_ACK (0x80) 应答，包含版本号
     *
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param major_version   输出参数：MCU 主版本号
     * @param minor_version   输出参数：MCU 次版本号
     * @param patch_version   输出参数：MCU 修订版本号
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     *
     * @return                true 表示获取成功，false 表示获取失败或超时
     */
    bool get_mcu_ver_sync(TcpServer *server, uint8_t &major_version, uint8_t &minor_version, uint8_t &patch_version, int timeout_ms = 1000);

    /**
     * @brief IP 地址和端口配置命令生成器
     * 
     * 根据MCU协议生成设置网络参数命令。
     * 
     * 协议格式：
     * [0]           = 0x01 (SET_IP_PORT 命令类型)
     * [1-4]         = 目标IP (大端序)
     * [5-6]         = 目标PORT (大端序)
     * [7-10]        = 本机IP (大端序)
     * [11-14]       = 本机MASK (大端序)
     * [15-18]       = 本机网关 (大端序)
     * 
     * @param target_ip       目标IP地址 (32位，大端序)
     * @param target_port     目标端口 (16位，大端序)
     * @param local_ip        本机IP地址 (32位，大端序)
     * @param local_mask      本机子网掩码 (32位，大端序)
     * @param local_gateway   本机网关地址 (32位，大端序)
     * @param output          输出缓冲区（至少19字节）
     * @param output_max      输出缓冲区最大大小
     * 
     * @return                成功返回指令长度（19字节），失败返回0
     */
    int build_set_ip_port_cmd(uint32_t target_ip, uint16_t target_port, uint32_t local_ip,
                              uint32_t local_mask, uint32_t local_gateway,
                              uint8_t* output, int output_max);

    /**
     * @brief SET_IP_PORT 命令应答解析函数
     * 
     * 根据MCU返回的SET_IP_PORT_ACK应答数据验证命令是否被正确接受。
     * 协议格式：
     * [0]   = 0x81 (SET_IP_PORT_ACK 应答命令ID)
     * 
     * @param data            应答数据缓冲区（至少1字节）
     * @param data_len        应答数据长度
     * 
     * @return                成功返回true（命令被正确接受），失败返回false
     */
    bool parse_set_ip_port_ack(const uint8_t* data, int data_len);


    /**
     * @brief IP 地址和端口配置便捷接口
     * 
     * 注意，当前设置IP后，设备重启上电生效，可能导致无法继续登录等问题
     * 
     * 一次性完成以下操作：
     * 1. 构建 SET_IP_PORT 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的应答
     * 4. 反馈配置是否成功
     * 
     * 协议流程：
     * - 发送：SET_IP_PORT (0x01) 命令
     * - 接收：SET_IP_PORT_ACK (0x81) 应答
     * 
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param target_ip       soc IP地址 (32位，大端序)
     * @param target_port     soc 端口 (16位，大端序)
     * @param local_ip        mcu IP地址 (32位，大端序)
     * @param local_mask      mcu子网掩码 (32位，大端序)
     * @param local_gateway   mcu网关地址 (32位，大端序)
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * 
     * @return                true 表示配置成功，false 表示配置失败或超时
     */
    bool set_ip_port_sync(TcpServer* server, uint32_t target_ip, uint16_t target_port,
                          uint32_t local_ip, uint32_t local_mask, uint32_t local_gateway,
                          int timeout_ms = 1000);




    /**
     * @brief IP 地址和端口查询命令生成器
     * 
     * 根据MCU协议生成获取网络参数命令。
     * 
     * 协议格式：
     * [0]           = 0x02 (GET_IP_PORT 命令类型)
     * 
     * @param output          输出缓冲区（至少1字节）
     * @param output_max      输出缓冲区最大大小
     * 
     * @return                成功返回指令长度（1字节），失败返回0
     */
    int build_get_ip_port_cmd(uint8_t* output, int output_max);

    /**
     * @brief GET_IP_PORT 命令应答解析函数
     * 
     * 根据MCU返回的GET_IP_PORT_ACK应答数据提取网络参数。
     * 协议格式：
     * [0]     = 0x82 (GET_IP_PORT_ACK 应答命令ID)
     * [1-4]   = 目标IP (大端序)
     * [5-6]   = 目标PORT (大端序)
     * [7-10]  = 本机IP (大端序)
     * [11-14] = 本机MASK (大端序)
     * [15-18] = 本机网关 (大端序)
     * 
     * @param data            应答数据缓冲区（至少19字节）
     * @param data_len        应答数据长度
     * @param target_ip       输出参数：目标IP地址
     * @param target_port     输出参数：目标端口
     * @param local_ip        输出参数：本机IP地址
     * @param local_mask      输出参数：本机子网掩码
     * @param local_gateway   输出参数：本机网关地址
     * 
     * @return                成功返回true，失败返回false
     */
    bool parse_get_ip_port_ack(const uint8_t* data, int data_len, uint32_t& target_ip, uint16_t& target_port,
                               uint32_t& local_ip, uint32_t& local_mask, uint32_t& local_gateway);

    /**
     * @brief IP 地址和端口查询便捷接口
     * 
     * 一次性完成以下操作：
     * 1. 构建 GET_IP_PORT 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的应答
     * 4. 反馈查询是否成功
     * 
     * 协议流程：
     * - 发送：GET_IP_PORT (0x02) 命令
     * - 接收：GET_IP_PORT_ACK (0x82) 应答
     * 
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param target_ip       输出参数：目标IP地址 (32位，大端序)
     * @param target_port     输出参数：目标端口 (16位，大端序)
     * @param local_ip        输出参数：本机IP地址 (32位，大端序)
     * @param local_mask      输出参数：本机子网掩码 (32位，大端序)
     * @param local_gateway   输出参数：本机网关地址 (32位，大端序)
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * 
     * @return                true 表示查询成功，false 表示查询失败或超时
     */
    bool get_ip_port_sync(TcpServer* server, uint32_t& target_ip, uint16_t& target_port,
                          uint32_t& local_ip, uint32_t& local_mask, uint32_t& local_gateway,
                          int timeout_ms = 1000);



    /**
     * @brief UART 波特率配置命令生成器
     * 
     * 根据MCU协议生成设置串口波特率命令。
     * 
     * 协议格式：
     * [0]    = 0x03 (SET_UART_BAUDRATE 命令类型)
     * [1-4]   = COM232_1 波特率 (32位，大端序)
     * [5-8]   = COM485_1 波特率 (32位，大端序)
     * [9-12]  = SOC 波特率 (32位，大端序，无效)
     * [13-16] = COM485_2 波特率 (32位，大端序)
     * [17-20] = COM232_2 波特率 (32位，大端序)
     * [21-24] = COM232_3 波特率 (32位，大端序)
     * [25-28] = COM232_4 波特率 (32位，大端序)
     * [29-32] = RTK 波特率 (32位，大端序，无效)
     * 
     * 支持的波特率：1200/2400/4800/7200/9600/14400/19200/28800/38400/57600/115200/230400/460800/921600/1843200
     * 
     * @param com232_1        COM232_1 波特率 (32位，大端序)
     * @param com485_1        COM485_1 波特率 (32位，大端序)
     * @param soc_baud        SOC 波特率 (32位，大端序，通常无效)
     * @param com485_2        COM485_2 波特率 (32位，大端序)
     * @param com232_2        COM232_2 波特率 (32位，大端序)
     * @param com232_3        COM232_3 波特率 (32位，大端序)
     * @param com232_4        COM232_4 波特率 (32位，大端序)
     * @param rtk_baud        RTK 波特率 (32位，大端序，通常无效)
     * @param output          输出缓冲区（至少33字节）
     * @param output_max      输出缓冲区最大大小
     * 
     * @return                成功返回指令长度（33字节），失败返回0
     */
    int build_set_uart_baudrate_cmd(uint32_t com232_1, uint32_t com485_1, uint32_t soc_baud,
                                    uint32_t com485_2, uint32_t com232_2, uint32_t com232_3,
                                    uint32_t com232_4, uint32_t rtk_baud,
                                    uint8_t* output, int output_max);

    /**
     * @brief SET_UART_BAUDRATE 命令应答解析函数
     * 
     * 根据MCU返回的SET_UART_BAUDRATE_ACK应答数据验证命令是否被正确接受。
     * 协议格式：
     * [0]   = 0x83 (SET_UART_BAUDRATE_ACK 应答命令ID)
     * 
     * @param data            应答数据缓冲区（至少1字节）
     * @param data_len        应答数据长度
     * 
     * @return                成功返回true（命令被正确接受），失败返回false
     */
    bool parse_set_uart_baudrate_ack(const uint8_t* data, int data_len);

    /**
     * @brief UART 波特率配置便捷接口（同步）
     * 
     * 一次性完成以下操作：
     * 1. 构建 SET_UART_BAUDRATE 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的应答
     * 4. 反馈配置是否成功
     * 
     * 协议流程：
     * - 发送：SET_UART_BAUDRATE (0x03) 命令
     * - 接收：SET_UART_BAUDRATE_ACK (0x83) 应答
     * 
     * 支持的波特率：1200/2400/4800/7200/9600/14400/19200/28800/38400/57600/115200/230400/460800/921600/1843200
     * 
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param com232_1        COM232_1 波特率 (32位，大端序)
     * @param com485_1        COM485_1 波特率 (32位，大端序)
     * @param soc_baud        SOC 波特率 (32位，大端序，通常无效)
     * @param com485_2        COM485_2 波特率 (32位，大端序)
     * @param com232_2        COM232_2 波特率 (32位，大端序)
     * @param com232_3        COM232_3 波特率 (32位，大端序)
     * @param com232_4        COM232_4 波特率 (32位，大端序)
     * @param rtk_baud        RTK 波特率 (32位，大端序，通常无效)
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * 
     * @return                true 表示配置成功，false 表示配置失败或超时
     */
    bool set_uart_baudrate_sync(TcpServer* server, uint32_t com232_1, uint32_t com485_1, uint32_t soc_baud,
                                uint32_t com485_2, uint32_t com232_2, uint32_t com232_3,
                                uint32_t com232_4, uint32_t rtk_baud,
                                int timeout_ms = 1000);



    /**
     * @brief UART 波特率查询命令生成器
     * 
     * 根据MCU协议生成获取串口波特率命令。
     * 
     * 协议格式：
     * [0]    = 0x04 (GET_UART_BAUDRATE 命令类型)
     * 
     * @param output          输出缓冲区（至少1字节）
     * @param output_max      输出缓冲区最大大小
     * 
     * @return                成功返回指令长度（1字节），失败返回0
     */
    int build_get_uart_baudrate_cmd(uint8_t* output, int output_max);

    /**
     * @brief GET_UART_BAUDRATE 命令应答解析函数
     *
     * 根据MCU返回的GET_UART_BAUDRATE_ACK应答数据提取波特率参数。
     * 协议格式：
     * [0]    = 0x84 (GET_UART_BAUDRATE_ACK 应答命令ID)
     * [1-4]   = COM232_1 波特率 (32位，大端序)
     * [5-8]   = COM485_1 波特率 (32位，大端序)
     * [9-12]  = SOC 波特率 (32位，大端序，无效)
     * [13-16] = COM485_2 波特率 (32位，大端序)
     * [17-20] = COM232_2 波特率 (32位，大端序)
     * [21-24] = COM232_3 波特率 (32位，大端序)
     * [25-28] = COM232_4 波特率 (32位，大端序)
     * [29-32] = RTK 波特率 (32位，大端序，无效)
     *
     * @param data            应答数据缓冲区（至少33字节）
     * @param data_len        应答数据长度
     * @param com232_1        输出参数：COM232_1 波特率
     * @param com485_1        输出参数：COM485_1 波特率
     * @param soc_baud        输出参数：SOC 波特率
     * @param com485_2        输出参数：COM485_2 波特率
     * @param com232_2        输出参数：COM232_2 波特率
     * @param com232_3        输出参数：COM232_3 波特率
     * @param com232_4        输出参数：COM232_4 波特率
     * @param rtk_baud        输出参数：RTK 波特率
     *
     * @return                成功返回true，失败返回false
     */
    bool parse_get_uart_baudrate_ack(const uint8_t* data, int data_len, uint32_t& com232_1, uint32_t& com485_1, uint32_t& soc_baud,
                                     uint32_t& com485_2, uint32_t& com232_2, uint32_t& com232_3,
                                     uint32_t& com232_4, uint32_t& rtk_baud);

    /**
     * @brief UART 波特率查询便捷接口（同步）
     * 
     * 一次性完成以下操作：
     * 1. 构建 GET_UART_BAUDRATE 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的应答
     * 4. 反馈查询是否成功
     * 
     * 协议流程：
     * - 发送：GET_UART_BAUDRATE (0x04) 命令
     * - 接收：GET_UART_BAUDRATE_ACK (0x84) 应答
     * 
     * 支持的波特率：1200/2400/4800/7200/9600/14400/19200/28800/38400/57600/115200/230400/460800/921600/1843200
     * 
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param com232_1        输出参数：COM232_1 波特率 (32位，大端序)
     * @param com485_1        输出参数：COM485_1 波特率 (32位，大端序)
     * @param soc_baud        输出参数：SOC 波特率 (32位，大端序)
     * @param com485_2        输出参数：COM485_2 波特率 (32位，大端序)
     * @param com232_2        输出参数：COM232_2 波特率 (32位，大端序)
     * @param com232_3        输出参数：COM232_3 波特率 (32位，大端序)
     * @param com232_4        输出参数：COM232_4 波特率 (32位，大端序)
     * @param rtk_baud        输出参数：RTK 波特率 (32位，大端序)
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * 
     * @return                true 表示查询成功，false 表示查询失败或超时
     */
    bool get_uart_baudrate_sync(TcpServer* server, uint32_t& com232_1, uint32_t& com485_1, uint32_t& soc_baud,
                                uint32_t& com485_2, uint32_t& com232_2, uint32_t& com232_3,
                                uint32_t& com232_4, uint32_t& rtk_baud,
                                int timeout_ms = 1000);



        /**
     * @brief GPIO 引脚输出控制命令生成器
     * 
     * 根据MCU协议生成GPIO引脚输出配置命令。该命令应通过 McuDevice::COMMAND 发送。
     * 
     * 协议格式
     * [0]   = 0x05 (SET_GPIO_POUT 命令类型)
     * [1]   = MCU_GPIO1-POUT (0=低电平, 1=高电平)
     * [2]   = MCU_GPIO2-POUT (0=低电平, 1=高电平)
     * [3]   = MCU_GPIO3-POUT (0=低电平, 1=高电平)
     * [4]   = MCU_GPIO4-POUT (0=低电平, 1=高电平)
     * [5]   = -PIO           固定0
     * [6]   = SYS_PPS-IN/OUT 固定0
     * 
     * @param gpio1_pout      GPIO1引脚输出级别（0或1）
     * @param gpio2_pout      GPIO2引脚输出级别（0或1）
     * @param gpio3_pout      GPIO3引脚输出级别（0或1）
     * @param gpio4_pout      GPIO4引脚输出级别（0或1）
     * @param output          输出缓冲区（至少7字节）
     * @param output_max      输出缓冲区最大大小
     * 
     * @return                成功返回指令长度，失败返回0
     */
    int build_gpio_pout_cmd(uint8_t gpio1_pout, uint8_t gpio2_pout, uint8_t gpio3_pout, uint8_t gpio4_pout,
                            uint8_t* output, int output_max);

    /**
     * @brief SET_GPIO_POUT 命令应答解析函数
     * 
     * 根据MCU返回的SET_GPIO_POUT_ACK应答数据验证命令是否被正确接受。
     * 协议格式：
     * [0]   = 0x85 (SET_GPIO_POUT_ACK 应答命令ID)
     * [1]   = 校验位（XOR校验码）
     * @param data            应答数据缓冲区（至少1字节）
     * @param data_len        应答数据长度
     * 
     * @return                成功返回true（命令被正确接受），失败返回false
     */
    bool parse_gpio_pout_ack(const uint8_t* data, int data_len);

    /**
     * @brief GPIO 引脚输出控制便捷接口（同步）
     * 
     * 1. 构建 GPIO 输出命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的应答
     * 4. 反馈设置是否成功
     * 
     * 协议流程：
     * - 发送：SET_GPIO_POUT (0x05) 命令
     * - 接收：SET_GPIO_POUT_ACK (0x85) 应答
     * 
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param gpio1_pout      GPIO1 引脚输出级别（0=低电平, 1=高电平）
     * @param gpio2_pout      GPIO2 引脚输出级别（0=低电平, 1=高电平）
     * @param gpio3_pout      GPIO3 引脚输出级别（0=低电平, 1=高电平）
     * @param gpio4_pout      GPIO4 引脚输出级别（0=低电平, 1=高电平）
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * 
     * @return                true 表示设置成功，false 表示设置失败或超时
     */
    bool set_gpio_pout_sync(TcpServer* server,
                            uint8_t gpio1_pout, uint8_t gpio2_pout, uint8_t gpio3_pout, uint8_t gpio4_pout,
                            int timeout_ms = 1000);



    /**
     * @brief GPIO PIN 状态查询命令生成器
     * 
     * 根据MCU协议生成获取GPIO PIN状态命令。
     * 
     * 协议格式：
     * [0]    = 0x06 (GET_GPIO_PIN 命令类型)
     * 
     * @param output          输出缓冲区（至少1字节）
     * @param output_max      输出缓冲区最大大小
     * 
     * @return                成功返回指令长度（1字节），失败返回0
     */
    int build_get_gpio_pin_cmd(uint8_t* output, int output_max);

    /**
     * @brief GET_GPIO_PIN 命令应答解析函数
     * 
     * 根据MCU返回的GET_GPIO_PIN_ACK应答数据提取GPIO PIN状态。
     * 协议格式：
     * [0]   = 0x86 (GET_GPIO_PIN_ACK 应答命令ID)
     * [1]   = MCU_GPIO1-PIN (0=低电平, 1=高电平)
     * [2]   = MCU_GPIO2-PIN (0=低电平, 1=高电平)
     * [3]   = MCU_GPIO3-PIN (0=低电平, 1=高电平)
     * [4]   = MCU_GPIO4-PIN (0=低电平, 1=高电平)
     * [5]   = MCU_GPIO1-PIO (状态标志)
     * [6]   = SYS_PPS-IN/OUT (状态标志)
     * 
     * @param data            应答数据缓冲区（至少7字节）
     * @param data_len        应答数据长度
     * @param gpio1_pin       输出参数：MCU_GPIO1-PIN 状态
     * @param gpio2_pin       输出参数：MCU_GPIO2-PIN 状态
     * @param gpio3_pin       输出参数：MCU_GPIO3-PIN 状态
     * @param gpio4_pin       输出参数：MCU_GPIO4-PIN 状态
     * @param gpio1_pio       输出参数：MCU_GPIO1-PIO 状态
     * @param sys_pps         输出参数：SYS_PPS-IN/OUT 状态
     * 
     * @return                成功返回true，失败返回false
     */
    bool parse_get_gpio_pin_ack(const uint8_t* data, int data_len, uint8_t& gpio1_pin, uint8_t& gpio2_pin,
                                uint8_t& gpio3_pin, uint8_t& gpio4_pin, uint8_t& gpio1_pio, uint8_t& sys_pps);

    /**
     * @brief GPIO PIN 状态查询便捷接口（同步）
     * 
     * 一次性完成以下操作：
     * 1. 构建 GET_GPIO_PIN 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的应答
     * 4. 反馈查询是否成功
     * 
     * 协议流程：
     * - 发送：GET_GPIO_PIN (0x06) 命令
     * - 接收：GET_GPIO_PIN_ACK (0x86) 应答
     * 
     * PIN状态解释：1=输入高，0=输入低
     * 
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param gpio1_pin       输出参数：MCU_GPIO1-PIN 状态 (1=高, 0=低)
     * @param gpio2_pin       输出参数：MCU_GPIO2-PIN 状态 (1=高, 0=低)
     * @param gpio3_pin       输出参数：MCU_GPIO3-PIN 状态 (1=高, 0=低)
     * @param gpio4_pin       输出参数：MCU_GPIO4-PIN 状态 (1=高, 0=低)
     * @param gpio1_pio       输出参数：MCU_GPIO1-PIO 状态标志
     * @param sys_pps         输出参数：SYS_PPS-IN/OUT 状态标志
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * 
     * @return                true 表示查询成功，false 表示查询失败或超时
     */
    bool get_gpio_pin_sync(TcpServer* server, uint8_t& gpio1_pin, uint8_t& gpio2_pin,
                           uint8_t& gpio3_pin, uint8_t& gpio4_pin, uint8_t& gpio1_pio, uint8_t& sys_pps,
                           int timeout_ms = 1000);



    /**
     * @brief LED 状态设置命令生成器
     * 
     * 根据MCU协议生成设置LED灯状态命令。
     * 
     * 协议格式：
     * [0]   = 0x07 (SET_LED_STATUS 命令类型)
     * [1]   = SYS_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * [2]   = RTK_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * [3]   = 4G_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * 
     * @param sys_led         SYS_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * @param rtk_led         RTK_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * @param led_4g          4G_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * @param output          输出缓冲区（至少4字节）
     * @param output_max      输出缓冲区最大大小
     * 
     * @return                成功返回指令长度（4字节），失败返回0
     */
    int build_set_led_status_cmd(uint8_t sys_led, uint8_t rtk_led, uint8_t led_4g,
                                 uint8_t* output, int output_max);

    /**
     * @brief SET_LED_STATUS 命令应答解析函数
     * 
     * 根据MCU返回的SET_LED_STATUS_ACK应答数据验证命令是否被正确接受。
     * 协议格式：
     * [0]   = 0x87 (SET_LED_STATUS_ACK 应答命令ID)
     * 
     * @param data            应答数据缓冲区（至少1字节）
     * @param data_len        应答数据长度
     * 
     * @return                成功返回true（命令被正确接受），失败返回false
     */
    bool parse_set_led_status_ack(const uint8_t* data, int data_len);

    /**
     * @brief LED 状态设置便捷接口（同步）
     * 
     * 一次性完成以下操作：
     * 1. 构建 SET_LED_STATUS 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的应答
     * 4. 反馈设置是否成功
     * 
     * 协议流程：
     * - 发送：SET_LED_STATUS (0x07) 命令
     * - 接收：SET_LED_STATUS_ACK (0x87) 应答
     * 
     * LED状态说明：2=闪烁, 1=常亮, 0=灭
     * 
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param sys_led         SYS_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * @param rtk_led         RTK_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * @param led_4g          4G_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * 
     * @return                true 表示设置成功，false 表示设置失败或超时
     */
    bool set_led_status_sync(TcpServer* server, uint8_t sys_led, uint8_t rtk_led, uint8_t led_4g,
                             int timeout_ms = 1000);



    /**
     * @brief LED 状态查询命令生成器
     * 
     * 根据MCU协议生成获取LED灯状态命令。
     * 
     * 协议格式：
     * [0]   = 0x08 (GET_LED_STATUS 命令类型)
     * 
     * @param output          输出缓冲区（至少1字节）
     * @param output_max      输出缓冲区最大大小
     * 
     * @return                成功返回指令长度（1字节），失败返回0
     */
    int build_get_led_status_cmd(uint8_t* output, int output_max);

    /**
     * @brief GET_LED_STATUS 命令应答解析函数
     * 
     * 根据MCU返回的GET_LED_STATUS_ACK应答数据提取LED状态。
     * 协议格式：
     * [0]   = 0x88 (GET_LED_STATUS_ACK 应答命令ID)
     * [1]   = SYS_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * [2]   = RTK_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * [3]   = 4G_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * 
     * @param data            应答数据缓冲区（至少4字节）
     * @param data_len        应答数据长度
     * @param sys_led         输出参数：SYS_LED 状态
     * @param rtk_led         输出参数：RTK_LED 状态
     * @param led_4g          输出参数：4G_LED 状态
     * 
     * @return                成功返回true，失败返回false
     */
    bool parse_get_led_status_ack(const uint8_t* data, int data_len, uint8_t& sys_led, uint8_t& rtk_led, uint8_t& led_4g);

    /**
     * @brief LED 状态查询便捷接口（同步）
     * 
     * 一次性完成以下操作：
     * 1. 构建 GET_LED_STATUS 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的应答
     * 4. 反馈查询是否成功
     * 
     * 协议流程：
     * - 发送：GET_LED_STATUS (0x08) 命令
     * - 接收：GET_LED_STATUS_ACK (0x88) 应答
     * 
     * LED状态说明：2=闪烁, 1=常亮, 0=灭
     * 
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param sys_led         输出参数：SYS_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * @param rtk_led         输出参数：RTK_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * @param led_4g          输出参数：4G_LED 状态 (0=灭, 1=常亮, 2=闪烁)
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * 
     * @return                true 表示查询成功，false 表示查询失败或超时
     */
    bool get_led_status_sync(TcpServer* server, uint8_t& sys_led, uint8_t& rtk_led, uint8_t& led_4g,
                             int timeout_ms = 1000);

    /**
     * @brief CAN 波特率配置命令生成器
     * 
     * 根据MCU协议生成设置CAN波特率命令。
     * 
     * 协议格式：
     * [0]   = 0x09 (SET_CAN_BAUDRATE 命令类型)
     * [1]   = CAN0 波特率 (0=500K, 1=250K, 2=1000K)
     * [2]   = CAN1 波特率 (0=500K, 1=250K, 2=1000K)
     * [3]   = CAN2 波特率 (0=500K, 1=250K, 2=1000K)
     * [4]   = CAN3 波特率 (0=500K, 1=250K, 2=1000K)
     * [5]   = CAN4 波特率 (0=500K, 1=250K, 2=1000K)
     * [6]   = CAN5 波特率 (0=500K, 1=250K, 2=1000K)
     * 
     * 波特率值说明：0=500K, 1=250K, 2=1000K
     * 
     * @param can0_baud       CAN0 波特率 (0=500K, 1=250K, 2=1000K)
     * @param can1_baud       CAN1 波特率 (0=500K, 1=250K, 2=1000K)
     * @param can2_baud       CAN2 波特率 (0=500K, 1=250K, 2=1000K)
     * @param can3_baud       CAN3 波特率 (0=500K, 1=250K, 2=1000K)
     * @param can4_baud       CAN4 波特率 (0=500K, 1=250K, 2=1000K)
     * @param can5_baud       CAN5 波特率 (0=500K, 1=250K, 2=1000K)
     * @param output          输出缓冲区（至少7字节）
     * @param output_max      输出缓冲区最大大小
     * 
     * @return                成功返回指令长度（7字节），失败返回0
     */
    int build_set_can_baudrate_cmd(uint8_t can0_baud, uint8_t can1_baud, uint8_t can2_baud,
                                   uint8_t can3_baud, uint8_t can4_baud, uint8_t can5_baud,
                                   uint8_t* output, int output_max);

    /**
     * @brief SET_CAN_BAUDRATE 命令应答解析函数
     * 
     * 根据MCU返回的SET_CAN_BAUDRATE_ACK应答数据验证命令是否被正确接受。
     * 协议格式：
     * [0]   = 0x89 (SET_CAN_BAUDRATE_ACK 应答命令ID)
     * 
     * @param data            应答数据缓冲区（至少1字节）
     * @param data_len        应答数据长度
     * 
     * @return                成功返回true（命令被正确接受），失败返回false
     */
    bool parse_set_can_baudrate_ack(const uint8_t* data, int data_len);

    /**
     * @brief CAN 波特率配置便捷接口（同步）
     * 
     * 注意，当前设置can波特率后，设备重启上电生效，可能导致can通信问题，需要适配修改
     * 
     * 一次性完成以下操作：
     * 1. 构建 SET_CAN_BAUDRATE 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的应答
     * 4. 反馈设置是否成功
     * 
     * 协议流程：
     * - 发送：SET_CAN_BAUDRATE (0x09) 命令
     * - 接收：SET_CAN_BAUDRATE_ACK (0x89) 应答
     * 
     * 波特率值说明：0=500K, 1=250K, 2=1000K
     * 
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param can0_baud       CAN0 波特率 (0=500K, 1=250K, 2=1000K)
     * @param can1_baud       CAN1 波特率 (0=500K, 1=250K, 2=1000K)
     * @param can2_baud       CAN2 波特率 (0=500K, 1=250K, 2=1000K)
     * @param can3_baud       CAN3 波特率 (0=500K, 1=250K, 2=1000K)
     * @param can4_baud       CAN4 波特率 (0=500K, 1=250K, 2=1000K)
     * @param can5_baud       CAN5 波特率 (0=500K, 1=250K, 2=1000K)
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * 
     * @return                true 表示配置成功，false 表示配置失败或超时
     */
    bool set_can_baudrate_sync(TcpServer* server, uint8_t can0_baud, uint8_t can1_baud, uint8_t can2_baud,
                               uint8_t can3_baud, uint8_t can4_baud, uint8_t can5_baud,
                               int timeout_ms = 1000);



    /**
     * @brief CAN 波特率查询命令生成器
     * 
     * 根据MCU协议生成获取CAN波特率命令。
     * 
     * 协议格式：
     * [0]   = 0x0A (GET_CAN_BAUDRATE 命令类型)
     * 
     * @param output          输出缓冲区（至少1字节）
     * @param output_max      输出缓冲区最大大小
     * 
     * @return                成功返回指令长度（1字节），失败返回0
     */
    int build_get_can_baudrate_cmd(uint8_t* output, int output_max);

    /**
     * @brief GET_CAN_BAUDRATE 命令应答解析函数
     * 
     * 根据MCU返回的GET_CAN_BAUDRATE_ACK应答数据解析6个CAN通道的波特率。
     * 协议格式：
     * [0]   = 0x8A (GET_CAN_BAUDRATE_ACK 应答命令ID)
     * [1]   = CAN0 波特率 (0=500K, 1=250K, 2=1000K)
     * [2]   = CAN1 波特率 (0=500K, 1=250K, 2=1000K)
     * [3]   = CAN2 波特率 (0=500K, 1=250K, 2=1000K)
     * [4]   = CAN3 波特率 (0=500K, 1=250K, 2=1000K)
     * [5]   = CAN4 波特率 (0=500K, 1=250K, 2=1000K)
     * [6]   = CAN5 波特率 (0=500K, 1=250K, 2=1000K)
     * 
     * @param data            应答数据缓冲区（至少7字节）
     * @param data_len        应答数据长度
     * @param can0_baud       CAN0 波特率输出 (0=500K, 1=250K, 2=1000K)
     * @param can1_baud       CAN1 波特率输出 (0=500K, 1=250K, 2=1000K)
     * @param can2_baud       CAN2 波特率输出 (0=500K, 1=250K, 2=1000K)
     * @param can3_baud       CAN3 波特率输出 (0=500K, 1=250K, 2=1000K)
     * @param can4_baud       CAN4 波特率输出 (0=500K, 1=250K, 2=1000K)
     * @param can5_baud       CAN5 波特率输出 (0=500K, 1=250K, 2=1000K)
     * 
     * @return                成功返回true（数据有效），失败返回false
     */
    bool parse_get_can_baudrate_ack(const uint8_t* data, int data_len, uint8_t& can0_baud, uint8_t& can1_baud,
                                    uint8_t& can2_baud, uint8_t& can3_baud, uint8_t& can4_baud, uint8_t& can5_baud);

    /**
     * @brief CAN 波特率查询便捷接口（同步）
     * 
     * 一次性完成以下操作：
     * 1. 构建 GET_CAN_BAUDRATE 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的应答并提取6个CAN通道的波特率
     * 4. 反馈查询是否成功
     * 
     * 协议流程：
     * - 发送：GET_CAN_BAUDRATE (0x0A) 命令
     * - 接收：GET_CAN_BAUDRATE_ACK (0x8A) 应答，包含6个CAN波特率
     * 
     * 波特率值说明：0=500K, 1=250K, 2=1000K
     * 
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param can0_baud       CAN0 波特率输出 (0=500K, 1=250K, 2=1000K)
     * @param can1_baud       CAN1 波特率输出 (0=500K, 1=250K, 2=1000K)
     * @param can2_baud       CAN2 波特率输出 (0=500K, 1=250K, 2=1000K)
     * @param can3_baud       CAN3 波特率输出 (0=500K, 1=250K, 2=1000K)
     * @param can4_baud       CAN4 波特率输出 (0=500K, 1=250K, 2=1000K)
     * @param can5_baud       CAN5 波特率输出 (0=500K, 1=250K, 2=1000K)
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * 
     * @return                true 表示查询成功，false 表示查询失败或超时
     */
    bool get_can_baudrate_sync(TcpServer* server, uint8_t& can0_baud, uint8_t& can1_baud, uint8_t& can2_baud,
                               uint8_t& can3_baud, uint8_t& can4_baud, uint8_t& can5_baud,
                               int timeout_ms = 1000);

                               
                             
    /**
     * @brief CAN 过滤器配置结构体
     * 
     * 用于配置单个CAN过滤器（通道号通过函数参数指定）
     */
    struct CanFilterConfig {
        uint32_t can_id;        ///< CAN ID (32位，小端序)
        uint8_t dir;            ///< 传输方向 (0=TX, 1=RX)
        uint8_t id_type;        ///< ID类型 (0=标准帧, 1=扩展帧)
        uint8_t data_len;       ///< 数据长度编码 (0-8或9-15的特殊编码)
        uint8_t fd_enable;      ///< CAN FD使能 (0=FALSE, 1=TRUE)
    };

    /**
     * @brief CAN 过滤器配置命令生成器
     * 
     * 根据MCU协议生成CAN过滤器配置命令。该命令用于设置指定CAN通道的过滤器规则。
     * 支持为单个CAN通道配置多个过滤器。
     * 
     * 协议格式：
     * [0]           = 0x0B (SET_CAN_FILTER 命令类型)
     * [1]           = CAN_HARDLINK (CAN通道号 0-5)
     * [2-9]         = 第一个过滤器配置 (ID_4B/DIR/ID_TYPE/DATA_LEN/FD)
     * [10-17]       = 第二个过滤器配置 (如果有)
     * ...以此类推
     * 
     * 单通道限制：
     * - CAN0最多15个
     * - CAN1/CAN2最多13个
     * - CAN3/CAN4/CAN5最多6个
     * 
     * @param can_hardlink    CAN硬件通道 (0-5)
     * @param filters         CAN过滤器配置数组指针（该数组中的所有过滤器应属于同一通道）
     * @param count           过滤器数量
     * @param output          输出缓冲区（至少 2+8*count 字节）
     * @param output_max      输出缓冲区最大大小
     * 
     * @return                成功返回指令长度，失败返回0
     */
    int build_can_filter_cmd(uint8_t can_hardlink, const CanFilterConfig* filters, int count, uint8_t* output, int output_max);

    /**
     * @brief SET_CAN_FILTER 命令应答解析函数
     * 
     * 根据MCU返回的SET_CAN_FILTER_ACK应答数据验证命令是否被正确接受。
     * 协议格式：
     * [0]   = 0x8B (SET_CAN_FILTER_ACK 应答命令ID)
     * 
     * @param data            应答数据缓冲区（至少1字节）
     * @param data_len        应答数据长度
     * 
     * @return                成功返回true（命令被正确接受），失败返回false
     */
    bool parse_can_filter_ack(const uint8_t* data, int data_len);

    /**
     * @brief CAN 过滤器配置便捷接口
     * 
     * 设置can过滤器只会重启生效，且收发can消息之前必须先设置过滤器，否则无法收发消息
     * 
     * 一次性完成以下操作：
     * 1. 构建 SET_CAN_FILTER 命令（为指定通道配置多个过滤器）
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的应答
     * 4. 反馈配置是否成功
     * 
     * 协议流程：
     * - 发送：SET_CAN_FILTER (0x0B) 命令
     * - 接收：SET_CAN_FILTER_ACK (0x8B) 应答
     * 
     * 单通道限制：
     * - CAN0最多15个过滤器
     * - CAN1和CAN2最多13个过滤器
     * - CAN3、CAN4和CAN5最多6个过滤器
     * 
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param can_hardlink    CAN硬件通道 (0-5)
     * @param filters         CAN过滤器配置数组指针（该数组中的所有过滤器应属于同一通道）
     * @param count           过滤器数量
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * 
     * @return                true 表示配置成功，false 表示配置失败或超时
     */
    bool set_can_filter_sync(TcpServer* server, uint8_t can_hardlink, const CanFilterConfig* filters, int count, 
                             int timeout_ms = 1000);




    /**
     * @brief CAN 过滤器查询命令生成器
     * 
     * 根据MCU协议生成CAN过滤器查询命令。用于查询指定CAN通道的所有过滤器配置。
     * 
     * 协议格式：
     * [0]   = 0x0C (GET_CAN_FILTER 命令类型)
     * [1]   = CAN_HARDLINK (CAN通道号 0-5)
     * 
     * @param can_hardlink    CAN硬件通道 (0-5)
     * @param output          输出缓冲区（至少2字节）
     * @param output_max      输出缓冲区最大大小
     * 
     * @return                成功返回2（指令长度），失败返回0
     */
    int build_get_can_filter_cmd(uint8_t can_hardlink, uint8_t* output, int output_max);

    /**
     * @brief GET_CAN_FILTER 命令应答解析函数
     * 
     * 根据MCU返回的GET_CAN_FILTER_ACK应答数据提取指定通道的所有过滤器配置。
     * 
     * 协议格式：
     * [0]         = 0x8C (GET_CAN_FILTER_ACK 应答命令ID)
     * [1]         = CAN_HARDLINK (CAN通道号 0-5)
     * [2-9]       = 第一个过滤器配置 (ID_4B/DIR/ID_TYPE/DATA_LEN/FD)
     * [10-17]     = 第二个过滤器配置 (如果存在)
     * ...以此类推，最多16个过滤器（128字节）
     * 
     * @param data            应答数据缓冲区（最多130字节）
     * @param data_len        应答数据长度
     * @param can_hardlink    输出参数：CAN通道号
     * @param filters         输出参数：过滤器配置数组（需预分配至少16个元素）
     * @param filter_count    输出参数：实际返回的过滤器数量
     * 
     * @return                成功返回true，失败返回false
     */
    bool parse_get_can_filter_ack(const uint8_t* data, int data_len, uint8_t& can_hardlink,
                                   CanFilterConfig* filters, uint16_t& filter_count);

    /**
     * @brief CAN 过滤器查询便捷接口
     * 
     * 一次性完成以下操作：
     * 1. 构建 GET_CAN_FILTER 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的过滤器配置
     * 4. 反馈查询是否成功
     * 
     * 协议流程：
     * - 发送：GET_CAN_FILTER (0x0C) + CAN_HARDLINK 命令
     * - 接收：GET_CAN_FILTER_ACK (0x8C) 应答，包含该通道的所有过滤器
     * 
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param can_hardlink    CAN硬件通道 (0-5)
     * @param filters         输出参数：过滤器配置数组（需预分配至少16个元素）
     * @param filter_count    输出参数：实际返回的过滤器数量
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * 
     * @return                true 表示查询成功，false 表示查询失败或超时
     */
    bool get_can_filter_sync(TcpServer* server, uint8_t can_hardlink, 
                             CanFilterConfig* filters, uint16_t& filter_count,
                             int timeout_ms = 1000);


                             
    /**
     * @brief MCU 关机命令生成器
     * 
     * 根据MCU协议生成关机命令。用于通知MCU执行下电流程。
     * 
     * 协议格式（1字节）：
     * ```
     * [0]   = 0x0D (SHUTDOWN_MCU 命令类型，无数据段)
     * ```
     * 
     * @param output          输出缓冲区（至少1字节）
     * @param output_max      输出缓冲区最大大小
     * 
     * @return                成功返回1（指令长度），失败返回0
     */
    int build_shutdown_mcu_cmd(uint8_t* output, int output_max);

    /**
     * @brief SHUTDOWN_MCU 命令应答解析函数
     * 
     * 根据MCU返回的SHUTDOWN_MCU_ACK应答数据验证命令是否被正确接受。
     * 
     * 协议格式（1字节）：
     * ```
     * [0]   = 0x8D (SHUTDOWN_MCU_ACK 应答命令ID)
     * ```
     * 
     * @param data            应答数据缓冲区（至少1字节）
     * @param data_len        应答数据长度
     * 
     * @return                成功返回true（命令被正确接受），失败返回false
     */
    bool parse_shutdown_mcu_ack(const uint8_t* data, int data_len);

    /**
     * @brief MCU 关机便捷接口
     * 
     * 发送之前需要soc先发命令，然后自己关机
     * 
     * 一次性完成以下操作：
     * 1. 构建 SHUTDOWN_MCU 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的应答
     * 4. 反馈关机是否成功
     * 
     * 协议流程：
     * - 发送：SHUTDOWN_MCU (0x0D) 命令
     * - 接收：SHUTDOWN_MCU_ACK (0x8D) 应答
     * 
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * 
     * @return                true 表示关机命令发送成功，false 表示失败或超时
     */
    bool shutdown_mcu_sync(TcpServer* server, int timeout_ms = 1000);



    
    /**
     * @brief MCU 参数复位命令生成器
     *
     * 根据MCU协议生成参数复位命令。用于通知MCU恢复默认参数。
     *
     * 协议格式（1字节）：
     * ```
     * [0]   = 0x0E (RESET_MCU 命令类型，无数据段)
     * ```
     *
     * @param output          输出缓冲区（至少1字节）
     * @param output_max      输出缓冲区最大大小
     *
     * @return                成功返回1（指令长度），失败返回0
     */
    int build_reset_mcu_cmd(uint8_t* output, int output_max);

    /**
     * @brief RESET_MCU 命令应答解析函数
     *
     * 根据MCU返回的RESET_MCU_ACK应答数据验证命令是否被正确接受。
     *
     * 协议格式（1字节）：
     * ```
     * [0]   = 0x8E (RESET_MCU_ACK 应答命令ID)
     * ```
     *
     * @param data            应答数据缓冲区（至少1字节）
     * @param data_len        应答数据长度
     *
     * @return                成功返回true（命令被正确接受），失败返回false
     */
    bool parse_reset_mcu_ack(const uint8_t* data, int data_len);

    /**
     * @brief MCU 参数复位便捷接口
     *
     * 清0所有底层的参数配置，慎用！
     * 
     * 一次性完成以下操作：
     * 1. 构建 RESET_MCU 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的应答
     * 4. 反馈参数复位是否成功
     *
     * 协议流程：
     * - 发送：RESET_MCU (0x0E) 命令
     * - 接收：RESET_MCU_ACK (0x8E) 应答
     *
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     *
     * @return                true 表示复位命令发送成功，false 表示失败或超时
     */
    bool reset_mcu_sync(TcpServer* server, int timeout_ms = 1000);

    /**
     * @brief MCU 自检命令生成器
     *
     * 根据MCU协议生成测试命令，用于触发MCU执行硬件自检。
     *
     * 协议格式（1字节）：
     * ```
     * [0]   = 0x0F (TEST_MCU 命令类型，无数据段)
     * ```
     *
     * @param output          输出缓冲区（至少1字节）
     * @param output_max      输出缓冲区最大大小
     *
     * @return                成功返回1（指令长度），失败返回0
     */
    int build_test_mcu_cmd(uint8_t* output, int output_max);

    /**
     * @brief TEST_MCU 命令应答解析函数
     *
     * 根据MCU返回的TEST_MCU_ACK应答数据解析自检结果。
     *
     * 协议格式（2字节）：
     * ```
     * [0]   = 0x8F (TEST_MCU_ACK 应答命令ID)
     * [1]   = 自检结果代码 (0-12)
     * ```
     *
     * @param data            应答数据缓冲区（至少2字节）
     * @param data_len        应答数据长度
     * @param test_result     输出参数：自检结果代码
     *
     * @return                成功返回true，失败返回false
     */
    bool parse_test_mcu_ack(const uint8_t* data, int data_len, uint8_t& test_result);

    /**
     * @brief MCU 自检便捷接口
     *
     * 一次性完成以下操作：
     * 1. 构建 TEST_MCU 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的自检结果
     * 4. 反馈自检是否成功
     *
     * 协议流程：
     * - 发送：TEST_MCU (0x0F) 命令
     * - 接收：TEST_MCU_ACK (0x8F) 应答，包含自检结果代码
     *
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param test_result     输出参数：自检结果代码 (0=成功, 1-12=错误类型)
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     *
     * @return                true 表示自检命令发送成功，false 表示失败或超时
     */
    bool test_mcu_sync(TcpServer* server, uint8_t& test_result, int timeout_ms = 1000);



    /**
     * @brief PPS 状态设置命令生成器
     *
     * 根据MCU协议生成PPS状态设置命令，用于配置PPS输入/输出模式。
     *
     * 协议格式（2字节）：
     * ```
     * [0]   = 0x10 (SET_PPS_STATUS 命令类型)
     * [1]   = PPS_STATUS (0=输入, 1=输出)
     * ```
     *
     * @param pps_status      PPS状态 (0=输入, 1=输出)
     * @param output          输出缓冲区（至少2字节）
     * @param output_max      输出缓冲区最大大小
     *
     * @return                成功返回2（指令长度），失败返回0
     */
    int build_set_pps_status_cmd(uint8_t pps_status, uint8_t* output, int output_max);

    /**
     * @brief SET_PPS_STATUS 命令应答解析函数
     *
     * 根据MCU返回的SET_PPS_STATUS_ACK应答数据验证命令是否被正确接受。
     *
     * 协议格式（1字节）：
     * ```
     * [0]   = 0x90 (SET_PPS_STATUS_ACK 应答命令ID)
     * ```
     *
     * @param data            应答数据缓冲区（至少1字节）
     * @param data_len        应答数据长度
     *
     * @return                成功返回true（命令被正确接受），失败返回false
     */
    bool parse_set_pps_status_ack(const uint8_t* data, int data_len);

    /**
     * @brief PPS 状态设置便捷接口
     *
     * 一次性完成以下操作：
     * 1. 构建 SET_PPS_STATUS 命令
     * 2. 同步发送命令并等待 MCU 回复
     * 3. 解析 MCU 返回的应答
     * 4. 反馈设置是否成功
     *
     * 协议流程：
     * - 发送：SET_PPS_STATUS (0x10) + PPS_STATUS
     * - 接收：SET_PPS_STATUS_ACK (0x90) 应答
     *
     * @param server          TcpServer 实例指针（用于发送和等待回复）
     * @param pps_status      PPS状态 (0=输入, 1=输出)
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     *
     * @return                true 表示命令发送成功，false 表示失败或超时
     */
    bool set_pps_status_sync(TcpServer* server, uint8_t pps_status, int timeout_ms = 1000);


    
    /**
     * @brief 获取PPS状态命令生成器
     *
     * 根据MCU协议生成获取PPS状态的命令。
     *
     * 协议格式（1字节）：
     * ```
     * [0]   = 0x11 (GET_PPS_STATUS 命令类型，无数据段)
     * ```
     *
     * @param output          输出缓冲区（至少1字节）
     * @param output_max      输出缓冲区最大大小
     * @return                成功返回1（指令长度），失败返回0
     */
    int build_get_pps_status_cmd(uint8_t* output, int output_max);

    /**
     * @brief GET_PPS_STATUS 命令应答解析函数
     *
     * 根据MCU返回的GET_PPS_STATUS_ACK应答数据提取PPS状态。
     *
     * 协议格式（2字节）：
     * ```
     * [0]   = 0x91 (GET_PPS_STATUS_ACK 应答命令ID)
     * [1]   = PPS_STATUS (0=输入,1=输出)
     * ```
     *
     * @param data            应答数据缓冲区（至少2字节）
     * @param data_len        应答数据长度
     * @param pps_status      输出参数：PPS状态
     * @return                成功返回true，失败返回false
     */
    bool parse_get_pps_status_ack(const uint8_t* data, int data_len, uint8_t& pps_status);

    /**
     * @brief 获取PPS状态便捷接口
     *
     * 发送 GET_PPS_STATUS 命令并解析返回的 PPS 状态。
     *
     * @param server          TcpServer 实例指针
     * @param pps_status      输出参数：PPS状态 (0=输入,1=输出)
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * @return                true 表示查询成功，false 表示失败或超时
     */
    bool get_pps_status_sync(TcpServer* server, uint8_t& pps_status, int timeout_ms = 1000);

    /**
     * @brief 查询当前APP地址命令生成器
     *
     * 协议格式（1字节）：
     * ```
     * [0]   = 0x50 (QUERY_UPDATE_PARTITION 命令类型，无数据段)
     * ```
     *
     * @param output          输出缓冲区（至少1字节）
     * @param output_max      输出缓冲区最大大小
     * @return                成功返回1（指令长度），失败返回0
     */
    int build_query_update_partition_cmd(uint8_t* output, int output_max);

    /**
     * @brief 查询当前APP地址应答解析函数
     *
     * 协议格式（2字节）：
     * ```
     * [0]   = 0xD0 (QUERY_UPDATE_PARTITION_ACK 应答命令ID)
     * [1]   = UPDATE_PARTITION (0x00=A区, 0x01=B区)
     * ```
     *
     * @param data            应答数据缓冲区（至少2字节）
     * @param data_len        应答数据长度
     * @param update_partition 输出参数：当前APP分区
     * @return                成功返回true，失败返回false
     */
    bool parse_query_update_partition_ack(const uint8_t* data, int data_len, uint8_t& update_partition);

    /**
     * @brief 查询当前APP地址便捷接口
     *
     * 协议流程：
     * - 发送：0x50
     * - 接收：0xD0 + UPDATE_PARTITION
     *
     * @param server          TcpServer 实例指针
     * @param update_partition 输出参数：当前APP分区
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * @return                true 表示查询成功，false 表示失败或超时
     */
    bool query_update_partition_sync(TcpServer* server, uint8_t& update_partition, int timeout_ms = 1000);

    /**
     * @brief 进入升级状态命令生成器
     *
     * 协议格式（6字节）：
     * ```
     * [0]   = 0x51 (ENTER_UPDATE_STATE 命令类型)
     * [1]   = UPDATE_PARTITION (0x00=A区, 0x01=B区)
     * [2-5] = UPDATE_DATA_TOTAL_SIZE (32位，大端序)
     * ```
     *
     * @param update_partition 升级目标分区
     * @param total_size       升级文件总大小（bin）
     * @param output           输出缓冲区（至少6字节）
     * @param output_max       输出缓冲区最大大小
     * @return                 成功返回6（指令长度），失败返回0
     */
    int build_enter_update_state_cmd(uint8_t update_partition, uint32_t total_size,
                                     uint8_t* output, int output_max);

    /**
     * @brief 进入升级状态应答解析函数
     *
     * 协议格式（1字节）：
     * ```
     * [0]   = 0xD1 (ENTER_UPDATE_STATE_ACK 应答命令ID)
     * ```
     *
     * @param data            应答数据缓冲区（至少1字节）
     * @param data_len        应答数据长度
     * @return                成功返回true，失败返回false
     */
    bool parse_enter_update_state_ack(const uint8_t* data, int data_len);

    /**
     * @brief 进入升级状态便捷接口
     *
     * 协议流程：
     * - 发送：0x51 + UPDATE_PARTITION + UPDATE_DATA_TOTAL_SIZE
     * - 接收：0xD1
     *
     * @param server          TcpServer 实例指针
     * @param update_partition 升级目标分区
     * @param total_size      升级文件总大小（bin）
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * @return                true 表示成功，false 表示失败或超时
     */
    bool enter_update_state_sync(TcpServer* server, uint8_t update_partition, uint32_t total_size,
                                 int timeout_ms = 1000);

    /**
     * @brief 擦除flash命令生成器
     *
     * 协议格式（1字节）：
     * ```
     * [0]   = 0x52 (ERASE_FLASH 命令类型)
     * ```
     *
     * @param output          输出缓冲区（至少1字节）
     * @param output_max      输出缓冲区最大大小
     * @return                成功返回1（指令长度），失败返回0
     */
    int build_erase_flash_cmd(uint8_t* output, int output_max);

    /**
     * @brief 擦除flash应答解析函数
     *
     * 协议格式（2字节）：
     * ```
     * [0]   = 0xD2 (ERASE_FLASH_ACK 应答命令ID)
     * [1]   = ERROR (0=成功, 1=失败)
     * ```
     *
     * @param data            应答数据缓冲区（至少2字节）
     * @param data_len        应答数据长度
     * @param error           输出参数：错误码
     * @return                成功返回true，失败返回false
     */
    bool parse_erase_flash_ack(const uint8_t* data, int data_len, uint8_t& error);

    /**
     * @brief 擦除flash便捷接口
     *
     * @param server          TcpServer 实例指针
     * @param error           输出参数：错误码
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * @return                true 表示命令发送并解析成功，false 表示失败或超时
     */
    bool erase_flash_sync(TcpServer* server, uint8_t& error, int timeout_ms = 1000);

    /**
     * @brief 发送升级数据命令生成器
     *
     * 协议格式：
     * ```
     * [0]   = 0x53 (WRITE_UPDATE_DATA 命令类型)
     * [1-4] = UPDATE_ADDR (32位，大端序)
     * [5-6] = UPDATE_DATA_SIZE (16位，大端序)
     * [7..] = UPDATE_DATA
     * ```
     *
     * @param update_addr     数据写入地址（32位，大端序）
     * @param update_data     升级数据
     * @param update_data_size 升级数据长度（最大1024字节）
     * @param output          输出缓冲区（至少 7 + update_data_size 字节）
     * @param output_max      输出缓冲区最大大小
     * @return                成功返回指令长度，失败返回0
     */
    int build_write_update_data_cmd(uint32_t update_addr, const uint8_t* update_data, uint16_t update_data_size,
                                    uint8_t* output, int output_max);

    /**
     * @brief 发送升级数据应答解析函数
     *
     * 协议格式（2字节）：
     * ```
     * [0]   = 0xD3 (WRITE_UPDATE_DATA_ACK 应答命令ID)
     * [1]   = ERROR (0=成功, 1=失败)
     * ```
     *
     * @param data            应答数据缓冲区（至少2字节）
     * @param data_len        应答数据长度
     * @param error           输出参数：错误码
     * @return                成功返回true，失败返回false
     */
    bool parse_write_update_data_ack(const uint8_t* data, int data_len, uint8_t& error);

    /**
     * @brief 发送升级数据便捷接口
     *
     * @param server          TcpServer 实例指针
     * @param update_addr     数据写入地址（32位，大端序）
     * @param update_data     升级数据
     * @param update_data_size 升级数据长度（最大1024字节）
     * @param error           输出参数：错误码
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * @return                true 表示命令发送并解析成功，false 表示失败或超时
     */
    bool write_update_data_sync(TcpServer* server, uint32_t update_addr, const uint8_t* update_data,
                                uint16_t update_data_size, uint8_t& error, int timeout_ms = 1000);

    /**
     * @brief 发送升级完成命令生成器
     *
     * 协议格式（1字节）：
     * ```
     * [0]   = 0x54 (FINISH_UPDATE 命令类型)
     * ```
     *
     * @param output          输出缓冲区（至少1字节）
     * @param output_max      输出缓冲区最大大小
     * @return                成功返回1（指令长度），失败返回0
     */
    int build_finish_update_cmd(uint8_t* output, int output_max);

    /**
     * @brief 发送升级完成应答解析函数
     *
     * 协议格式（2字节）：
     * ```
     * [0]   = 0xD4 (FINISH_UPDATE_ACK 应答命令ID)
     * [1]   = ERROR (0=成功, 1=失败)
     * ```
     *
     * @param data            应答数据缓冲区（至少2字节）
     * @param data_len        应答数据长度
     * @param error           输出参数：错误码
     * @return                成功返回true，失败返回false
     */
    bool parse_finish_update_ack(const uint8_t* data, int data_len, uint8_t& error);

    /**
     * @brief 发送升级完成便捷接口
     *
     * @param server          TcpServer 实例指针
     * @param error           输出参数：错误码
     * @param timeout_ms      等待 MCU 回复的超时时间（毫秒，默认1000ms）
     * @return                true 表示命令发送并解析成功，false 表示失败或超时
     */
    bool finish_update_sync(TcpServer* server, uint8_t& error, int timeout_ms = 1000);

private:
    // CAN 帧信息常量
    static constexpr uint8_t CAN_FF_EXTENDED = 0x80;  // Bit7: 1 = 扩展帧，0 = 标准帧
    static constexpr uint8_t CAN_FF_STANDARD = 0x00;
    static constexpr uint8_t CAN_RTR_REMOTE = 0x40;   // Bit6: 1 = 远程帧，0 = 数据帧
    static constexpr uint8_t CAN_RTR_DATA = 0x00;
    static constexpr uint8_t CAN_DLC_MASK = 0x0F;     // Bit3-0: DLC (数据长度编码)

    /**
     * @brief 将数据长度转换为 DLC 编码
     * 
     * @param len 数据长度（0-64）
     * @return DLC 编码值（0-15）
     */
    uint8_t can_len_to_dlc(int len);

    /**
     * @brief 参数验证
     * 
     * @param is_extended    是否为扩展帧
     * @param len            数据长度
     * @return               true 表示参数有效
     */
    bool validate_can_frame_params(bool is_extended, int len);
};

#endif

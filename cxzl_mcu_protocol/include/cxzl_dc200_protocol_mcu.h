#ifndef CXZL_DC200_PROTOCOL_MCU_H
#define CXZL_DC200_PROTOCOL_MCU_H

#pragma once
#include <string>
#include <thread>
#include <atomic>
#include <mutex>
#include <queue>
#include <condition_variable>
#include <functional>
#include <netinet/in.h>
#include <cstdint>
#include <unordered_map>
#include <vector>

//mcu通信协议头类型
enum class McuDevice : uint8_t {
    COMMAND    = 0,    
    CAN0       = 1,
    CAN1       = 2,
    CAN2       = 3,
    CAN3       = 4,
    CAN4       = 5,
    CAN5       = 6,
    RS232_1    = 7,
    RS232_2    = 8,
    RS232_3    = 9,
    RS232_4    = 10,
    RTK        = 11,
    RS485_1    = 12,
    RS485_2    = 13,
};

class TcpServer {
public:
    explicit TcpServer(int port);
    ~TcpServer();

    // CAN 帧解析结构体（解析后的CAN数据）
    struct CanFrame {
        bool is_extended;                   // true = 扩展帧，false = 标准帧
        bool is_remote;                     // true = 远程帧，false = 数据帧
        uint32_t can_id;                    // CAN ID
        std::vector<uint8_t> data;          // 数据内容
    };
    
    // CAN 专用回调类型
    using CanMessageHandler = std::function<void(const CanFrame&)>;

    //用作485/232回调
    using TypedMessageHandler = std::function<void(const uint8_t*, uint16_t)>;

    // 启动服务器
    bool cxzl_communication_start();

    // 停止服务器
    void cxzl_communication_stop();

    // 向已连接的设备发送数据不等待回复
    bool cxzl_sendto_mcu(McuDevice dev, const uint8_t* data, size_t length);

    /**
     * @brief 同步发送命令并等待回复
     * 
     * @param dev               目标设备
     * @param cmd_data          命令数据指针
     * @param cmd_length        命令长度
     * @param response_buffer   响应数据缓冲区
     * @param response_max_len  响应缓冲区大小
     * @param timeout_ms        等待超时时间（毫秒），0表示不超时
     * 
     * @return                  实际接收的响应数据长度，0表示失败或超时
     * 
     * @note                    该接口会阻塞当前线程直到收到回复或超时
     *                          同一时刻同一设备类型只能有一个待处理请求
     */
    size_t cxzl_sendto_mcu_sync(McuDevice dev, const uint8_t* cmd_data, size_t cmd_length,
                                uint8_t* response_buffer, size_t response_max_len,
                                int timeout_ms = 1000);

    //设置can接收处理函数回调
    void cxzl_register_recv_handler_can0(CanMessageHandler handler);
    void cxzl_register_recv_handler_can1(CanMessageHandler handler);
    void cxzl_register_recv_handler_can2(CanMessageHandler handler);
    void cxzl_register_recv_handler_can3(CanMessageHandler handler);
    void cxzl_register_recv_handler_can4(CanMessageHandler handler);
    void cxzl_register_recv_handler_can5(CanMessageHandler handler);
    
    //485/232接收处理函数注册
    void cxzl_register_recv_handler_rs232_1(TypedMessageHandler handler);
    void cxzl_register_recv_handler_rs232_2(TypedMessageHandler handler);
    void cxzl_register_recv_handler_rs232_3(TypedMessageHandler handler);
    void cxzl_register_recv_handler_rs232_4(TypedMessageHandler handler);
    void cxzl_register_recv_handler_rs485_1(TypedMessageHandler handler);
    void cxzl_register_recv_handler_rs485_2(TypedMessageHandler handler);
    

private:
    void accept_thread_func();
    void recv_thread_func();            //接收入队
    void dispatch_thread_func();        //从接收队列取消息并分发
    void send_thread_func();            //从发送队列取消息并发送
    void dispatch_message(uint8_t type, const uint8_t* data, uint16_t len);
    
    // CAN 帧解析辅助函数（从二进制数据解析出 CanFrame）
    bool cxzl_parse_can_frame(const uint8_t* data, uint16_t len, CanFrame& frame);


    int server_fd{-1};
    int client_sock{-1};
    int port{0};
    std::atomic<bool> tcp_running{false};

    std::thread accept_thread;
    std::thread recv_thread;
    std::thread dispatch_thread;        //分发线程
    std::thread send_thread;            //发送线程
    
    std::mutex client_mutex;
    
    //接收消息队列结构体
    struct Message {
        std::vector<uint8_t> data;  // 原始 TCP 数据块
    };
    
    std::queue<Message> message_queue;
    std::mutex queue_mutex;
    std::condition_variable queue_cv;
    
    //发送消息队列结构体
    struct SendMessage {
        std::vector<uint8_t> buffer;  // 已打包的完整协议数据
        size_t bytes_to_send;          // 需要发送的字节数
    };
    
    std::queue<SendMessage> send_queue;
    std::mutex send_mutex;
    std::condition_variable send_cv;
    
    //常量定义
    static constexpr size_t MAX_QUEUE_SIZE = 100;      // 接收队列最大消息数
    static constexpr size_t MAX_SEND_QUEUE_SIZE = 100; // 发送队列最大消息数

    // cmd命令同步等待回复
    std::mutex sync_mutex;                              // 保护同步等待的互斥锁
    std::condition_variable sync_cv;                    // 用于等待响应的条件变量
    std::vector<uint8_t> sync_response_data;            // 存储响应数据
    bool sync_waiting{false};                           // 是否正在等待响应

    std::mutex handler_mutex;
    std::unordered_map<uint8_t, TypedMessageHandler> handler_map;
    
    //CAN 帧解析版本的 handler 映射
    std::unordered_map<uint8_t, CanMessageHandler> can_handler_map;
};

#endif
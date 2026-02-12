/*
cxzl_dc200_protocol_mcu.cpp
tcp通信类实现 by wlyin 2025/11/18
*/
#include <iostream>
#include <unistd.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <cstring>
#include <condition_variable> 
#include <memory>
#include <chrono> 

#include "cxzl_dc200_protocol_mcu.h"
#include "cxzl_log.h"

//解析数据状态机
enum ParseState {
    STATE_HEADER1,
    STATE_HEADER2,
    STATE_TYPE,
    STATE_LENGTH1,
    STATE_LENGTH2,
    STATE_DATA,
    STATE_XOR
};

//数据固定包头
constexpr uint8_t SOCMCU_HEADER_1 = 0x55;
constexpr uint8_t SOCMCU_HEADER_2 = 0xAA;

// CAN 帧信息常量
constexpr uint8_t CAN_FF_EXTENDED = 0x80;  // Bit7: 1 = 扩展帧，0 = 标准帧
constexpr uint8_t CAN_FF_STANDARD = 0x00;
constexpr uint8_t CAN_RTR_REMOTE = 0x40;   // Bit6: 1 = 远程帧，0 = 数据帧
constexpr uint8_t CAN_RTR_DATA = 0x00;
constexpr uint8_t CAN_DLC_MASK = 0x0F;     // Bit3-0: DLC (数据长度编码)

#define MAX_SEND_SIZE 2048
#define MAX_RECV_SIZE 2048

TcpServer::TcpServer(int port) : port(port) {
}

TcpServer::~TcpServer() {
    cxzl_communication_stop();
}

bool TcpServer::cxzl_communication_start() {
    //避免重复启动服务
    if (tcp_running) {
        LOG_WARNING(ErrorCode::ERR_NONE, "Server already running");
        return false;
    }

    // 创建 TCP 套接字
    server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) {
        LOG_ERROR(ErrorCode::ERR_CONNECT, "Failed to create socket: %d", errno);
        return false;
    }

    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(port);

    if (bind(server_fd, (sockaddr*)&addr, sizeof(addr)) < 0) {
        LOG_ERROR(ErrorCode::ERR_CONNECT, "Bind failed: %d", errno);
        close(server_fd);
        return false;
    }

    if (listen(server_fd, SOMAXCONN) < 0) {
        LOG_ERROR(ErrorCode::ERR_CONNECT, "Listen failed: %d", errno);
        close(server_fd);
        return false;
    }

    tcp_running = true;
    accept_thread = std::thread(&TcpServer::accept_thread_func, this);
    LOG_INFO(ErrorCode::ERR_NONE, "TCP Server started on port %d", port);
    return true;
}


void TcpServer::cxzl_communication_stop() {
    tcp_running = false;

    if (server_fd >= 0) {
        close(server_fd);
        server_fd = -1;
    }

    // 唤醒dispatch和send线程，让它们检查tcp_running标志并退出
    queue_cv.notify_all();
    send_cv.notify_all();

    if (accept_thread.joinable()) {
        accept_thread.join();
    }

    if (recv_thread.joinable()) {
        recv_thread.join();
    }

    if (dispatch_thread.joinable()) {
        dispatch_thread.join();
    }

    if (send_thread.joinable()) {
        send_thread.join();
    }

    std::lock_guard<std::mutex> lock(client_mutex);
    if (client_sock >= 0) {
        close(client_sock);
        client_sock = -1;
    }

    LOG_INFO(ErrorCode::ERR_NONE, "TCP Server stopped");
}


void TcpServer::accept_thread_func() {
    while (tcp_running) {
        sockaddr_in client_addr{};
        socklen_t client_len = sizeof(client_addr);
        int sock = accept(server_fd, (sockaddr*)&client_addr, &client_len);
        if (sock < 0) {
            if (tcp_running) {
                LOG_WARNING(ErrorCode::ERR_CONNECT, "Accept failed: %s", strerror(errno));
            }
            continue;
        }

        {
            std::lock_guard<std::mutex> lock(client_mutex);
            if (client_sock >= 0) {
                LOG_WARNING(ErrorCode::ERR_CONNECT, "Replacing existing client socket (fd=%d) with new fd=%d", client_sock, sock);
                shutdown(client_sock, SHUT_RDWR);
                close(client_sock);
            }
            client_sock = sock;
        }

        LOG_INFO(ErrorCode::ERR_NONE, "Client connected, fd=%d, starting recv, dispatch and send threads", sock);

        // 启动recv、dispatch和send线程
        if (recv_thread.joinable()) {
            recv_thread.join();
        }
        if (dispatch_thread.joinable()) {
            dispatch_thread.join();
        }
        if (send_thread.joinable()) {
            send_thread.join();
        }
        
        recv_thread = std::thread(&TcpServer::recv_thread_func, this);
        dispatch_thread = std::thread(&TcpServer::dispatch_thread_func, this);
        send_thread = std::thread(&TcpServer::send_thread_func, this);
    }
}


// recv线程：接收 TCP 原始数据流，直接入队
void TcpServer::recv_thread_func() {
    LOG_INFO(ErrorCode::ERR_NONE, "Recv thread started (Raw TCP stream → queue only)");
    
    uint8_t temp_buf[MAX_RECV_SIZE];
    
    while (tcp_running) {
        // 直接尝试接收，失败时再加锁处理
        ssize_t recv_len = recv(client_sock, temp_buf, sizeof(temp_buf), 0);
        
        if (recv_len <= 0) {
            if (recv_len < 0) {
                LOG_WARNING(ErrorCode::ERR_CONNECT, "Client recv error: %s", strerror(errno));
            } else {
                LOG_WARNING(ErrorCode::ERR_CONNECT, "Client disconnected");
            }
            
            // 接收失败时加锁关闭 socket
            {
                std::lock_guard<std::mutex> lock(client_mutex);
                close(client_sock);
                client_sock = -1;
            }
            
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        
        if (recv_len > 0) {
            LOG_INFO(ErrorCode::ERR_NONE, "Received %zd bytes from TCP", recv_len);
            
            Message raw_msg;
            raw_msg.data.assign(temp_buf, temp_buf + recv_len);
            
            {
                std::unique_lock<std::mutex> q_lock(queue_mutex);
                
                // 等待队列有空间或线程停止
                queue_cv.wait(q_lock, [this] { 
                    return message_queue.size() < MAX_QUEUE_SIZE || !tcp_running; 
                });
                
                if (tcp_running && message_queue.size() < MAX_QUEUE_SIZE) {
                    // 入队
                    message_queue.push(raw_msg);
                    
                    size_t queue_sz = message_queue.size();

                    //通知队列有新数据
                    queue_cv.notify_one();
                    
                    LOG_INFO(ErrorCode::ERR_NONE, 
                            "Enqueued: %zd bytes, queue size: %zu/%zu", 
                            recv_len, queue_sz, MAX_QUEUE_SIZE);
                }
            }
            
            if (!tcp_running) break;
        }
    }
    
    LOG_INFO(ErrorCode::ERR_NONE, "Recv thread exited");
}

// dispatch线程：从队列取原始数据块 → 在内部缓冲区中做状态机解析 → 分发完整包
void TcpServer::dispatch_thread_func() {
    LOG_INFO(ErrorCode::ERR_NONE, "Dispatch thread started (Queue → Parse → Dispatch, lock-free)");
    
    // 解析缓冲区（持续积累 TCP 数据）
    std::vector<uint8_t> parse_buf;
    parse_buf.reserve(MAX_RECV_SIZE * 2);
    
    // 解析状态机变量（本线程私有，无需同步）
    int parse_state = STATE_HEADER1;
    uint8_t msg_type = 0;
    uint16_t msg_length = 0;
    uint8_t xor_calc = 0;
    uint16_t data_index = 0;
    std::vector<uint8_t> msg_data;
    msg_data.reserve(MAX_RECV_SIZE - 6);
    
    while (tcp_running) {
        Message raw_msg;
        bool has_msg = false;
        
        //出队
        {
            std::unique_lock<std::mutex> q_lock(queue_mutex);
            
            // 等待新数据或线程停止
            queue_cv.wait(q_lock, [this] { 
                return !message_queue.empty() || !tcp_running; 
            });
            
            if (!message_queue.empty()) {
                raw_msg = message_queue.front();
                message_queue.pop();
                has_msg = true;
                
                LOG_INFO(ErrorCode::ERR_NONE, 
                       "Dequeued: %zu bytes, queue size: %zu", 
                       raw_msg.data.size(), message_queue.size());
                
                // 通知 recv 线程有队列空间
                queue_cv.notify_one();
            }
        }
        

        if (has_msg) {
            // 追加新收到的数据到 parse_buf
            parse_buf.insert(parse_buf.end(), raw_msg.data.begin(), raw_msg.data.end());
            LOG_INFO(ErrorCode::ERR_NONE, "Parse buffer contains: %zu bytes after append", parse_buf.size());
        }
        
        // 从 parse_buf 中逐字节解析，直到遇到不完整的包或无法继续
        size_t parse_pos = 0;
        bool need_more_data = false;
        
        while (parse_pos < parse_buf.size() && !need_more_data) {
            uint8_t byte = parse_buf[parse_pos];
            
            switch (parse_state) {
                case STATE_HEADER1:
                    if (byte == SOCMCU_HEADER_1) {
                        xor_calc = byte;
                        parse_state = STATE_HEADER2;
                    }
                    parse_pos++;
                    break;
                    
                case STATE_HEADER2:
                    if (byte == SOCMCU_HEADER_2) {
                        xor_calc ^= byte;
                        parse_state = STATE_TYPE;
                    } else {
                        parse_state = STATE_HEADER1;
                    }
                    parse_pos++;
                    break;
                    
                case STATE_TYPE:
                    msg_type = byte;
                    xor_calc ^= byte;
                    parse_state = STATE_LENGTH1;
                    parse_pos++;
                    break;
                    
                case STATE_LENGTH1:
                    msg_length = static_cast<uint16_t>(byte) << 8;
                    xor_calc ^= byte;
                    parse_state = STATE_LENGTH2;
                    parse_pos++;
                    break;
                    
                case STATE_LENGTH2:
                    msg_length |= static_cast<uint16_t>(byte);
                    xor_calc ^= byte;
                    data_index = 0;
                    parse_pos++;
                    
                    //检查缓冲区剩余长度是否足够数据解析
                    {
                        size_t remaining = parse_buf.size() - parse_pos;
                        size_t needed = msg_length + 1;  // data + xor
                        
                        if (remaining < needed) {
                            LOG_INFO(ErrorCode::ERR_NONE, 
                                    "Incomplete: need %zu, have %zu → waiting for more data", 
                                    needed, remaining);
                            // 回退parse_pos到包头，设置标志退出循环
                            parse_pos -= 5;  // 回到HEADER1
                            parse_state = STATE_HEADER1;
                            need_more_data = true;
                            break;
                        }
                    }
                    
                    if (msg_length > MAX_RECV_SIZE - 6) {
                        LOG_WARNING(ErrorCode::ERR_BADDATA, "Frame too long: %u", msg_length);
                        parse_state = STATE_HEADER1;
                    } else {
                        parse_state = STATE_DATA;
                        msg_data.clear();
                    }
                    break;
                    
                case STATE_DATA:
                    xor_calc ^= byte;
                    msg_data.push_back(byte);  //存储纯数据
                    data_index++;
                    parse_pos++;
                    
                    if (data_index == msg_length) {
                        parse_state = STATE_XOR;
                    }
                    break;
                    
                case STATE_XOR:
                    if (byte == xor_calc) {
                        LOG_INFO(ErrorCode::ERR_NONE, 
                               "Complete packet: type=%d, length=%u", 
                               msg_type, msg_length);
                        
                        dispatch_message(msg_type, msg_data.data(), msg_data.size());
                    } else {
                        LOG_WARNING(ErrorCode::ERR_BADDATA, 
                                   "XOR mismatch (expected=%02X, got=%02X)", 
                                   xor_calc, byte);
                    }
                    
                    parse_state = STATE_HEADER1;
                    parse_pos++;
                    break;
                    
                default:
                    parse_state = STATE_HEADER1;
                    parse_pos++;
                    break;
            }
        }
        
        if (parse_pos == 0) {
            // 缓冲区为空
        } else if (parse_pos >= parse_buf.size()) {
            // 数据消耗完
            parse_buf.clear();
        } else {
            // 数据未消耗完parse_pos > 0 && parse_pos < size
            size_t remaining = parse_buf.size() - parse_pos;
            std::memmove(parse_buf.data(), 
                       parse_buf.data() + parse_pos, 
                       remaining);
            parse_buf.resize(remaining);
        }
    }
    
    LOG_INFO(ErrorCode::ERR_NONE, "Dispatch thread exited");
}


//分发接收到的消息到注册的处理函数
void TcpServer::dispatch_message(uint8_t type, const uint8_t* data, uint16_t len) {

    // cmd
    if (type == static_cast<uint8_t>(McuDevice::COMMAND)) {
        std::lock_guard<std::mutex> lock(sync_mutex);
        if (sync_waiting) {
            // 存储响应数据并唤醒等待线程
            sync_response_data.assign(data, data + len);
            sync_cv.notify_one();
            LOG_INFO(ErrorCode::ERR_NONE, 
                    "Sync response received for COMMAND, data length: %u", len);
            return;  // ✓ 同步请求处理完毕，不继续分发
        }
    }

    // 判断是否为 CAN 类型消息（CAN0-5）
    bool is_can_device = (type >= static_cast<uint8_t>(McuDevice::CAN0) && 
                          type <= static_cast<uint8_t>(McuDevice::CAN5));
    
    if (is_can_device) {
        
        // CAN 设备处理：仅在查找时持锁
        CanMessageHandler can_handler = nullptr;

        {
            std::lock_guard<std::mutex> lock(handler_mutex);
            auto can_it = can_handler_map.find(type);
            if (can_it != can_handler_map.end()) {
                can_handler = can_it->second;
            }
        }
        
        if (can_handler) {
            CanFrame frame;
            if (cxzl_parse_can_frame(data, len, frame)) {
                LOG_DEBUG(ErrorCode::ERR_NONE, 
                         "CAN[%d] dispatch to parsed handler: ID=0x%X, len=%u",
                         type, frame.can_id, frame.data.size());
                can_handler(frame);
                return; 
            }
            // 解析失败，日志记录但继续尝试原始回调
            LOG_WARNING(ErrorCode::ERR_BADDATA, 
                       "Failed to parse CAN frame for CAN%d, trying raw handler",
                       type - static_cast<uint8_t>(McuDevice::CAN0));
        }
    }
    
    // RS485/RS232 处理：仅在查找时持锁
    TypedMessageHandler raw_handler = nullptr;

    {
        std::lock_guard<std::mutex> lock(handler_mutex);
        auto raw_it = handler_map.find(type);
        if (raw_it != handler_map.end()) {
            raw_handler = raw_it->second;
        }
    }
    
    if (raw_handler) {
        LOG_DEBUG(ErrorCode::ERR_NONE, 
                 "Device[%u] dispatch to raw handler: len=%u",
                 type, len);
        raw_handler(data, len);
        return;
    }
    
    // 未注册处理函数
    LOG_WARNING(ErrorCode::ERR_BADDATA, 
               "No handler registered for device type %u (data_len=%u)",
               type, len);
}


// send线程：从发送队列取打好的包 → 通过TCP发送
void TcpServer::send_thread_func() {
    LOG_INFO(ErrorCode::ERR_NONE, "Send thread started (Send queue → TCP socket, ordered and thread-safe)");
    
    while (tcp_running) {
        SendMessage send_msg;
        bool send_has_msg = false;
        
        //出队
        {
            std::unique_lock<std::mutex> s_lock(send_mutex);
            
            // 等待新数据或线程停止
            send_cv.wait(s_lock, [this] { 
                return !send_queue.empty() || !tcp_running; 
            });
            
            if (!send_queue.empty()) {
                send_msg = send_queue.front();
                send_queue.pop();
                send_has_msg = true;

                LOG_INFO(ErrorCode::ERR_NONE, 
                       "Dequeued to send: %zu bytes, send queue size: %zu", 
                       send_msg.bytes_to_send, send_queue.size());
                
                // 通知 cxzl_sendto_mcu 有队列空间
                send_cv.notify_one();
            }
        }

        LOG_INFO(ErrorCode::ERR_NONE, "send_has_msg=%d", send_has_msg);

        if (send_has_msg) {
            // 实际发送数据到 TCP socket           
            LOG_INFO(ErrorCode::ERR_NONE, "About to send %zu bytes to socket", send_msg.bytes_to_send);
            
            ssize_t total_sent = 0;
            while (total_sent < (ssize_t)send_msg.bytes_to_send) {
                ssize_t sent = send(client_sock, 
                                   send_msg.buffer.data() + total_sent, 
                                   send_msg.bytes_to_send - total_sent, 
                                   0);
                if (sent < 0) {
                    LOG_ERROR(ErrorCode::ERR_CONNECT, "Send failed: %s (errno=%d, total_sent=%zd/%zu)", 
                             strerror(errno), errno, total_sent, send_msg.bytes_to_send);
                    
                    // 失败时加锁关闭 socket
                    {
                        std::lock_guard<std::mutex> lock(client_mutex);
                        close(client_sock);
                        client_sock = -1;
                    }
                    break;
                }
                total_sent += sent;
                LOG_DEBUG(ErrorCode::ERR_NONE, "Sent %zd bytes, total progress: %zd/%zu", sent, total_sent, send_msg.bytes_to_send);
            }
            
            if (total_sent == (ssize_t)send_msg.bytes_to_send) {
                LOG_INFO(ErrorCode::ERR_NONE, "Successfully sent all %zd bytes to MCU", total_sent);
            } else {
                LOG_WARNING(ErrorCode::ERR_CONNECT, "Incomplete send: %zd/%zu bytes sent", total_sent, send_msg.bytes_to_send);
            }
        }
    }
    
    LOG_INFO(ErrorCode::ERR_NONE, "Send thread exited");
}


//CAN 帧解析函数
/**
 * 从协议数据中解析 CAN 帧
 * 
 * 协议数据格式：
 * [Byte0: FrameInfo] [Bytes1-4: CAN_ID] [Bytes5+: Data]
 * 
 * FrameInfo:
 *   Bit7: FF (1=扩展帧, 0=标准帧)
 *   Bit6: RTR (1=远程帧, 0=数据帧)
 *   Bit3-0: DLC (数据长度编码)
 */
bool TcpServer::cxzl_parse_can_frame(const uint8_t* data, uint16_t len, CanFrame& frame) {
    // 至少需要 5 字节：1(FrameInfo) + 4(ID)
    if (data == nullptr || len < 5) {
        LOG_WARNING(ErrorCode::ERR_BADDATA, "CAN frame too short: %u bytes", len);
        return false;
    }
    
    uint8_t frame_info = data[0];
    
    // 解析帧类型
    frame.is_extended = (frame_info & 0x80) != 0;
    
    // 解析远程帧标志
    frame.is_remote = (frame_info & 0x40) != 0;
    
    // 解析 CAN ID（4字节，高位在前）
    frame.can_id = (static_cast<uint32_t>(data[1]) << 24) |
                   (static_cast<uint32_t>(data[2]) << 16) |
                   (static_cast<uint32_t>(data[3]) << 8) |
                   (static_cast<uint32_t>(data[4]));
    
    // 解析数据（从 Byte5 开始）
    uint16_t data_len = len - 5;  // 去掉前 5 个字节的帧头
    frame.data.clear();
    if (data_len > 0) {
        frame.data.assign(data + 5, data + 5 + data_len);
    }
    
    LOG_INFO(ErrorCode::ERR_NONE, 
            "Parsed CAN frame: FF=%d, RTR=%d, ID=0x%X, DataLen=%u",
            frame.is_extended ? 1 : 0, frame.is_remote ? 1 : 0, frame.can_id, data_len);
    
    return true;
}


bool TcpServer::cxzl_sendto_mcu(McuDevice dev, const uint8_t* data, size_t length) 
{
    //校验长度
    if (length > MAX_SEND_SIZE) {
        LOG_WARNING(ErrorCode::ERR_BADDATA, "Data length too large: %u", (unsigned int)length);
        return false;
    }

    uint8_t buffer[MAX_SEND_SIZE + 6];  // 2 bytes header + 1 byte type + 2 bytes length + data + 1 byte xor
    int pos = 0;

    //构造数据包
    buffer[pos++] = SOCMCU_HEADER_1;
    buffer[pos++] = SOCMCU_HEADER_2;
    buffer[pos++] = static_cast<uint8_t>(dev);
    buffer[pos++] = (length >> 8) & 0xFF;
    buffer[pos++] = length & 0xFF;

    for (size_t i = 0; i < length; ++i) {
        buffer[pos++] = data[i];
    }

    //XOR 校验，从包头开始
    uint8_t xor_calc = 0;
    for (int i = 0; i < pos; ++i) {
        xor_calc ^= buffer[i];
    }
    buffer[pos++] = xor_calc;

    bool enqueue_success = false;
    size_t queue_sz = 0;
    
    {
        std::unique_lock<std::mutex> s_lock(send_mutex);
        
        // 等待队列有空间或线程停止
        send_cv.wait(s_lock, [this] { 
            return send_queue.size() < MAX_SEND_QUEUE_SIZE || !tcp_running; 
        });
        
        if (tcp_running && send_queue.size() < MAX_SEND_QUEUE_SIZE) {
            // 入队
            SendMessage msg;
            msg.buffer.assign(buffer, buffer + pos);
            msg.bytes_to_send = pos;
            send_queue.push(msg);
            
            queue_sz = send_queue.size();
            enqueue_success = true;
            
            // 通知 send 线程有新数据（锁内）
            send_cv.notify_one();
        }
    }
    
    // 锁释放后输出日志
    if (enqueue_success) {
        LOG_INFO(ErrorCode::ERR_NONE, 
                "Enqueued to send: %d bytes, send queue size: %zu/%zu", 
                pos, queue_sz, MAX_SEND_QUEUE_SIZE);
        return true;
    } else {
        if (!tcp_running) {
            LOG_WARNING(ErrorCode::ERR_CONNECT, "TCP not running, cannot send");
        } else {
            LOG_WARNING(ErrorCode::ERR_BADDATA, "Send queue full, failed to enqueue");
        }
        return false;
    }
}


// 同步发送：阻塞式等待MCU回复（仅限COMMAND类型，一发一收模式）
size_t TcpServer::cxzl_sendto_mcu_sync(McuDevice dev, const uint8_t* cmd_data, size_t cmd_length,
                                       uint8_t* response_buffer, size_t response_max_len,
                                       int timeout_ms) 
{
    if (cmd_length > MAX_SEND_SIZE || !response_buffer || response_max_len == 0) {
        LOG_WARNING(ErrorCode::ERR_BADDATA, "Invalid parameters for sync send");
        return 0;
    }

    // 设置同步等待标志
    {
        std::lock_guard<std::mutex> lock(sync_mutex);
        sync_waiting = true;
        sync_response_data.clear();
    }

    // 异步发送命令
    if (!cxzl_sendto_mcu(dev, cmd_data, cmd_length)) {
        std::lock_guard<std::mutex> lock(sync_mutex);
        sync_waiting = false;
        LOG_ERROR(ErrorCode::ERR_CONNECT, "Failed to send command for sync request");
        return 0;
    }

    // 等待响应
    size_t response_len = 0;
        
    {
        std::unique_lock<std::mutex> lock(sync_mutex);
        bool received = sync_cv.wait_for(
            lock, 
            std::chrono::milliseconds(timeout_ms),
            [this] { return !sync_response_data.empty() || !tcp_running; }
        );

        if (!received) {
            // 真正超时（未被notify唤醒）
            sync_waiting = false;
            LOG_WARNING(ErrorCode::ERR_TIMEOUT, 
                       "Timeout waiting for sync response (timeout: %d ms)", timeout_ms);
        } else if (sync_response_data.empty()) {
            // 被唤醒但响应为空（可能tcp_running = false）
            sync_waiting = false;
            LOG_WARNING(ErrorCode::ERR_TIMEOUT, 
                       "Wait notified but no response data (tcp_running=%d)", (bool)tcp_running);
        } else {
            // 收到有效响应
            response_len = std::min(response_max_len, sync_response_data.size());
            std::memcpy(response_buffer, sync_response_data.data(), response_len);
            
            LOG_INFO(ErrorCode::ERR_NONE, 
                    "Sync response received: %zu bytes", response_len);
            
            sync_waiting = false;
            sync_response_data.clear();
        }
    }

    return response_len;
}


//can0接收处理函数注册
void TcpServer::cxzl_register_recv_handler_can0(CanMessageHandler handler) {
    std::lock_guard<std::mutex> lock(handler_mutex);
    can_handler_map[static_cast<uint8_t>(McuDevice::CAN0)] = handler;
}

//can1接收处理函数注册
void TcpServer::cxzl_register_recv_handler_can1(CanMessageHandler handler) {
    std::lock_guard<std::mutex> lock(handler_mutex);
    can_handler_map[static_cast<uint8_t>(McuDevice::CAN1)] = handler;
}

//can2接收处理函数注册
void TcpServer::cxzl_register_recv_handler_can2(CanMessageHandler handler) {
    std::lock_guard<std::mutex> lock(handler_mutex);
    can_handler_map[static_cast<uint8_t>(McuDevice::CAN2)] = handler;
}

//can3接收处理函数注册
void TcpServer::cxzl_register_recv_handler_can3(CanMessageHandler handler) {
    std::lock_guard<std::mutex> lock(handler_mutex);
    can_handler_map[static_cast<uint8_t>(McuDevice::CAN3)] = handler;
}

//can4接收处理函数注册
void TcpServer::cxzl_register_recv_handler_can4(CanMessageHandler handler) {
    std::lock_guard<std::mutex> lock(handler_mutex);
    can_handler_map[static_cast<uint8_t>(McuDevice::CAN4)] = handler;
}

//can5接收处理函数注册
void TcpServer::cxzl_register_recv_handler_can5(CanMessageHandler handler) {
    std::lock_guard<std::mutex> lock(handler_mutex);
    can_handler_map[static_cast<uint8_t>(McuDevice::CAN5)] = handler;
}
 
//rs232_1接收处理函数注册
void TcpServer::cxzl_register_recv_handler_rs232_1(TypedMessageHandler handler) {
    std::lock_guard<std::mutex> lock(handler_mutex);
    handler_map[static_cast<uint8_t>(McuDevice::RS232_1)] = handler;
}

//rs232_2接收处理函数注册
void TcpServer::cxzl_register_recv_handler_rs232_2(TypedMessageHandler handler) {
    std::lock_guard<std::mutex> lock(handler_mutex);
    handler_map[static_cast<uint8_t>(McuDevice::RS232_2)] = handler;
}

//rs232_3接收处理函数注册
void TcpServer::cxzl_register_recv_handler_rs232_3(TypedMessageHandler handler) {
    std::lock_guard<std::mutex> lock(handler_mutex);
    handler_map[static_cast<uint8_t>(McuDevice::RS232_3)] = handler;
}

//rs232_4接收处理函数注册
void TcpServer::cxzl_register_recv_handler_rs232_4(TypedMessageHandler handler) {
    std::lock_guard<std::mutex> lock(handler_mutex);
    handler_map[static_cast<uint8_t>(McuDevice::RS232_4)] = handler;
}


//rs485_1接收处理函数注册
void TcpServer::cxzl_register_recv_handler_rs485_1(TypedMessageHandler handler) {
    std::lock_guard<std::mutex> lock(handler_mutex);
    handler_map[static_cast<uint8_t>(McuDevice::RS485_1)] = handler;
}   

//rs485_2接收处理函数注册
void TcpServer::cxzl_register_recv_handler_rs485_2(TypedMessageHandler handler) {
    std::lock_guard<std::mutex> lock(handler_mutex);
    handler_map[static_cast<uint8_t>(McuDevice::RS485_2)] = handler;
}
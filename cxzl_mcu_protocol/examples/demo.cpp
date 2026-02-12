#include <iostream>
#include <thread>
#include <chrono>
#include <iomanip>
#include <atomic>
#include <cctype>
#include <cstring>
#include "../include/cxzl_dc200_protocol_mcu.h"
#include "../include/cxzl_build_message.h"
#include "../include/cxzl_log.h"

/*测试所有对外接口*/

// 全局计数器和控制变量
static int recv_count = 0;
static std::atomic<bool> running(true);
static std::atomic<int> test_mode(0);  // 0=idle, 1=CAN test, 2=RS485 test
static uint8_t pps_status_toggle = 1;  // 0=input, 1=output; toggles on each 'u' press
static uint8_t gpio_toggle = 1;        // 0=low, 1=high; toggles on each '8' press

/**
 * 打印完整的协议包
 */
void print_protocol_packet(const std::string& prefix, const uint8_t* buffer, size_t len) {
    std::cout << prefix << " packet (size=" << len << "): ";
    for (size_t i = 0; i < len; i++) {
        std::cout << std::hex << std::setfill('0') << std::setw(2) << (int)buffer[i] << " ";
    }
    std::cout << std::dec << std::endl;
}


/**
 * CAN0 接收回调
 */
void on_can0_received_parsed(const TcpServer::CanFrame& frame) {
    recv_count++;
    
    std::cout << "\n[CAN0] Received frame (total: " << recv_count << ")" << std::endl;
    std::cout << "  Extended: " << (frame.is_extended ? "Yes(0x80)" : "No(0x00)") 
              << " | Remote: " << (frame.is_remote ? "Yes(0x40)" : "No(0x00)") << std::endl;
    std::cout << "  CAN ID: 0x" << std::hex << std::setfill('0') << std::setw(8) << frame.can_id << std::dec 
              << " | Data Length: " << frame.data.size() << " bytes" << std::endl;
    
    if (frame.data.size() > 0) {
        std::cout << "  Payload: ";
        for (size_t i = 0; i < frame.data.size(); i++) {
            std::cout << std::hex << std::setfill('0') << std::setw(2)
                      << (int)frame.data[i] << " ";
        }
        std::cout << std::dec << std::endl;
    }
    std::cout << "> ";
    std::cout.flush();
}

/**
 * CAN1 接收回调
 */
void on_can1_received_parsed(const TcpServer::CanFrame& frame) {
    recv_count++;
    
    std::cout << "\n[CAN1] Received frame (total: " << recv_count << ")" << std::endl;
    std::cout << "  Extended: " << (frame.is_extended ? "Yes(0x80)" : "No(0x00)") 
              << " | Remote: " << (frame.is_remote ? "Yes(0x40)" : "No(0x00)") << std::endl;
    std::cout << "  CAN ID: 0x" << std::hex << std::setfill('0') << std::setw(8) << frame.can_id << std::dec 
              << " | Data Length: " << frame.data.size() << " bytes" << std::endl;
    
    if (frame.data.size() > 0) {
        std::cout << "  Payload: ";
        for (size_t i = 0; i < frame.data.size(); i++) {
            std::cout << std::hex << std::setfill('0') << std::setw(2)
                      << (int)frame.data[i] << " ";
        }
        std::cout << std::dec << std::endl;
    }
    std::cout << "> ";
    std::cout.flush();
}

/**
 * RS232_1 接收回调
 */
void on_rs232_1_received(const uint8_t* data, uint16_t len) {
    recv_count++;
    
    std::cout << "\n[RS232_1] Received " << len << " bytes (total: " << recv_count << ")" << std::endl;
    std::cout << "  Payload: ";
    for (uint16_t i = 0; i < len; i++) {
        std::cout << std::hex << std::setfill('0') << std::setw(2)
                  << (int)data[i] << " ";
    }
    std::cout << std::dec << std::endl;
    std::cout << "> ";
    std::cout.flush();
}

void on_rs232_2_received(const uint8_t* data, uint16_t len) {
    recv_count++;
    
    std::cout << "\n[RS232_2] Received " << len << " bytes (total: " << recv_count << ")" << std::endl;
    std::cout << "  Payload: ";
    for (uint16_t i = 0; i < len; i++) {
        std::cout << std::hex << std::setfill('0') << std::setw(2)
                  << (int)data[i] << " ";
    }
    std::cout << std::dec << std::endl;
    std::cout << "> ";
    std::cout.flush();
}

/**
 * RS485_1 接收回调
 */
void on_rs485_1_received(const uint8_t* data, uint16_t len) {
    recv_count++;
    
    std::cout << "\n[RS485_1] Received " << len << " bytes (total: " << recv_count << ")" << std::endl;
    std::cout << "  Payload: ";
    for (uint16_t i = 0; i < len; i++) {
        std::cout << std::hex << std::setfill('0') << std::setw(2)
                  << (int)data[i] << " ";
    }
    std::cout << std::dec << std::endl;
    std::cout << "> ";
    std::cout.flush();
}

void on_rs485_2_received(const uint8_t* data, uint16_t len) {
    recv_count++;
    
    std::cout << "\n[RS485_2] Received " << len << " bytes (total: " << recv_count << ")" << std::endl;
    std::cout << "  Payload: ";
    for (uint16_t i = 0; i < len; i++) {
        std::cout << std::hex << std::setfill('0') << std::setw(2)
                  << (int)data[i] << " ";
    }
    std::cout << std::dec << std::endl;
    std::cout << "> ";
    std::cout.flush();
}

int main() {
    // 初始化日志 - 存储到当前工作目录
    CxzlLog::initialize("./cxzl_interactive_demo.log");
    CxzlLog::setLogLevel(LogLevel::INFO);
    
    std::cout << "\n========== MCU Protocol Demo ==========" << std::endl;
    std::cout << "Protocol Format: [0x55][0xAA][Type][Len_H][Len_L][Data...][XOR]" << std::endl;
    std::cout << "Device Types: CAN0=1, CAN1=2, RS232_1=7, RS485_1=12" << std::endl;
    std::cout << "========================================\n" << std::endl;
    
    // 创建 TCP 服务器实例
    TcpServer server(9001);
    
    // 启动服务器
    if (!server.cxzl_communication_start()) {
        std::cerr << "Failed to start server" << std::endl;
        return 1;
    }
    std::cout << "[OK] Server started on port 9001" << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(1));
    
    // 注册接收回调
    server.cxzl_register_recv_handler_can0(on_can0_received_parsed);
    server.cxzl_register_recv_handler_can1(on_can1_received_parsed);
    server.cxzl_register_recv_handler_rs232_1(on_rs232_1_received);
    server.cxzl_register_recv_handler_rs232_2(on_rs232_2_received);
    server.cxzl_register_recv_handler_rs485_1(on_rs485_1_received);
    server.cxzl_register_recv_handler_rs485_2(on_rs485_2_received);

    std::cout << "[OK] Handlers registered" << std::endl;
    std::cout << "\nAvailable Commands:" << std::endl;
    std::cout << "  1=CAN Test, 2=RS485/RS232 Test, 3=MCU Ver Query, 4=SET_IP_PORT" << std::endl;
    std::cout << "  5=GET_IP_PORT, 6=SET_UART_BAUDRATE, 7=GET_UART_BAUDRATE, 8=GPIO Output" << std::endl;
    std::cout << "  9=GET_GPIO_PIN, 0=SET_LED_STATUS, w=GET_LED_STATUS, e=SET_CAN_BAUDRATE" << std::endl;
    std::cout << "  r=GET_CAN_BAUDRATE, t=SET Filters, y=GET Filters, u=Set PPS, i=GET PPS, o=Reset MCU" << std::endl;
    std::cout << "  p=Shutdown MCU, a=Test MCU, z=Query APP, x=Enter Update, c=Erase Flash" << std::endl;
    std::cout << "  v=Write Update Data, b=Finish Update, s=Statistics, q=Quit\n" << std::endl;
    
    // 测试线程指针
    std::thread* test_thread = nullptr;
    
    std::string input;
    
    while (running) {
        std::cout << "> ";
        std::cout.flush();
        
        if (!std::getline(std::cin, input)) {
            running = false;
            break;
        }
        
        if (input.empty()) continue;
        
        char cmd = input[0];
        
        switch (cmd) {
            case '1': {
                // 停止前一个测试
                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                
                // 启动CAN测试
                std::cout << "\n=== CAN Continuous Test Started ===" << std::endl;
                std::cout << "CAN0: Type=0x01, CAN1: Type=0x02" << std::endl;
                std::cout << "Protocol: [0x55][0xAA][Type][Len_H][Len_L][CAN_Frame...][XOR]\n" << std::endl;
                
                test_mode = 1;
                recv_count = 0;
                test_thread = new std::thread([&server]() {
                    ProtocolMessageBuilder can_builder;
                    uint8_t frame_buffer[256];
                    int test_count = 0;
                    
                    while (running && test_mode == 1) {
                        // 标准数据帧：CAN0，ID=0x01，8字节数据
                        {
                            uint8_t can_data[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, (uint8_t)(test_count & 0xFF), 0x88};
                            int frame_size = can_builder.build_can_frame(
                                false, false, 0x01, can_data, 8, frame_buffer, 256
                            );
                            if (frame_size > 0) {
                                std::cout << "[CAN0] Sending Type=0x01, Frame (size=" << frame_size << "): ";
                                for (int i = 0; i < frame_size; i++) {
                                    std::cout << std::hex << std::setfill('0') << std::setw(2)
                                              << (int)frame_buffer[i] << " ";
                                }
                                std::cout << std::dec << std::endl;
                                
                                if (server.cxzl_sendto_mcu(McuDevice::CAN0, frame_buffer, frame_size)) {
                                    std::cout << "[CAN0] Sent frame #" << ++test_count << " (expect Type=0x01 in echo)" << std::endl;
                                } else {
                                    std::cout << "[CAN0] Send failed!" << std::endl;
                                }
                            } else {
                                std::cout << "[CAN0] Frame build failed!" << std::endl;
                            }
                        }
                        
                        std::this_thread::sleep_for(std::chrono::milliseconds(200));
                        
                        // 扩展数据帧：CAN1，ID=0x11111111，8字节数据
                        {
                            uint8_t can_data[8] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06,(uint8_t)(test_count & 0xFF), 0x0C};
                            int frame_size = can_builder.build_can_frame(
                                true, false, 0x11111111, can_data, 8, frame_buffer, 256
                            );
                            if (frame_size > 0) {
                                std::cout << "[CAN1] Sending Type=0x02, Frame (size=" << frame_size << "): ";
                                for (int i = 0; i < frame_size; i++) {
                                    std::cout << std::hex << std::setfill('0') << std::setw(2)
                                              << (int)frame_buffer[i] << " ";
                                }
                                std::cout << std::dec << std::endl;
                                
                                if (server.cxzl_sendto_mcu(McuDevice::CAN1, frame_buffer, frame_size)) {
                                    std::cout << "[CAN1] Sent frame #" << ++test_count << " (expect Type=0x02 in echo)" << std::endl;
                                } else {
                                    std::cout << "[CAN1] Send failed!" << std::endl;
                                }
                            } else {
                                std::cout << "[CAN1] Frame build failed!" << std::endl;
                            }
                        }
                        
                        std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    }
                    std::cout << "\n=== CAN Test Stopped ===" << std::endl;
                });
                break;
            }
            
            case '2': {
                // 停止前一个测试
                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                
                // 启动RS485测试
                std::cout << "\n=== RS485/RS232 Continuous Test Started ===" << std::endl;
                std::cout << "RS232_1: Type=0x07, RS485_1: Type=0x0C" << std::endl;
                std::cout << "Protocol: [0x55][0xAA][Type][Len_H][Len_L][RawData...][XOR]\n" << std::endl;
                test_mode = 2;
                recv_count = 0;
                test_thread = new std::thread([&server]() {
                    int test_count = 0;
                    
                    while (running && test_mode == 2) {
                        // 发送 RS232_1 数据（8字节）
                        {
                            uint8_t data[8] = {0xAA, 0xBB, (uint8_t)(test_count & 0xFF), 0xDD, 0xEE, 0xFF, 0x00, 0x11};
                            std::cout << "[RS232_1] Sending Type=0x07, Raw data (size=8): ";
                            for (int i = 0; i < 8; i++) {
                                std::cout << std::hex << std::setfill('0') << std::setw(2) << (int)data[i] << " ";
                            }
                            std::cout << std::dec << std::endl;
                            
                            if (server.cxzl_sendto_mcu(McuDevice::RS232_1, data, sizeof(data))) {
                                std::cout << "[RS232_1] Sent #" << ++test_count << " (expect Type=0x07 in echo)" << std::endl;
                            } else {
                                std::cout << "[RS232_1] Send failed!" << std::endl;
                            }
                        }
                        
                        std::this_thread::sleep_for(std::chrono::milliseconds(300));
                        
                        // 发送 RS485_1 数据（10字节）
                        {
                            uint8_t data[10] = {0x55, 0xAA, 0x11, 0x22, (uint8_t)(test_count & 0xFF), 
                                               0x44, 0x55, 0x66, 0x77, 0x88};
                            std::cout << "[RS485_1] Sending Type=0x0C, Raw data (size=10): ";
                            for (int i = 0; i < 10; i++) {
                                std::cout << std::hex << std::setfill('0') << std::setw(2) << (int)data[i] << " ";
                            }
                            std::cout << std::dec << std::endl;
                            
                            if (server.cxzl_sendto_mcu(McuDevice::RS485_1, data, sizeof(data))) {
                                std::cout << "[RS485_1] Sent #" << test_count << " (expect Type=0x0C in echo)" << std::endl;
                            } else {
                                std::cout << "[RS485_1] Send failed!" << std::endl;
                            }
                        }
                        
                        std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    }
                    std::cout << "\n=== RS485 Test Stopped ===" << std::endl;
                });
                break;
            }
            

            
            case '3': {
                // 停止前一个测试
                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                
                // MCU 版本号查询测试
                std::cout << "\n=== MCU Version Query Test ===" << std::endl;
                
                ProtocolMessageBuilder ver_builder;
                uint8_t major_version = 0;
                uint8_t minor_version = 0;
                uint8_t patch_version = 0;
                
                std::cout << "[MCU Ver Test] Querying MCU version..." << std::endl;
                if (ver_builder.get_mcu_ver_sync(&server, major_version, minor_version, patch_version, 5000)) {
                    std::cout << "[MCU Ver Test] MCU Version: " << (int)major_version << "."
                              << (int)minor_version << "." << (int)patch_version << std::endl;
                } else {
                    std::cout << "[MCU Ver Test] Failed to get MCU version or timeout" << std::endl;
                }
                
                std::cout << "\n=== MCU Version Query Test Completed ===" << std::endl;
                break;
            }

            case '4': {
                // 停止前一个测试
                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                
                // SET_IP_PORT 测试
                std::cout << "\n=== SET_IP_PORT Test ===" << std::endl;
                
                ProtocolMessageBuilder net_builder;
                
                uint32_t target_ip = 0xC0A80101;      // 192.168.1.1
                uint16_t target_port = 5000;
                uint32_t local_ip = 0xC0A80102;       // 192.168.1.2
                uint32_t local_mask = 0xFFFFFF00;     // 255.255.255.0
                uint32_t local_gateway = 0xC0A80101;  // 192.168.1.1
                
                std::cout << "[SET_IP_PORT] Setting target IP: 0x" << std::hex << target_ip 
                          << ", Port: " << std::dec << target_port << std::endl;
                if (net_builder.set_ip_port_sync(&server, target_ip, target_port, local_ip, local_mask, local_gateway, 5000)) {
                    std::cout << "[SET_IP_PORT] SUCCESS" << std::endl;
                } else {
                    std::cout << "[SET_IP_PORT] FAILED or timeout" << std::endl;
                }
                
                std::cout << "=== SET_IP_PORT Test Completed ===\n" << std::endl;
                break;
            }
                
        
            case '5': {
                // 停止前一个测试
                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                
                // GET_IP_PORT 测试
                std::cout << "\n=== GET_IP_PORT Test ===" << std::endl;
                
                ProtocolMessageBuilder net_builder;
                uint32_t query_target_ip = 0;
                uint16_t query_target_port = 0;
                uint32_t query_local_ip = 0;
                uint32_t query_local_mask = 0;
                uint32_t query_local_gateway = 0;
                
                std::cout << "[GET_IP_PORT] Querying network parameters..." << std::endl;
                if (net_builder.get_ip_port_sync(&server, query_target_ip, query_target_port, query_local_ip, query_local_mask, query_local_gateway, 5000)) {
                    std::cout << "[GET_IP_PORT] SUCCESS" << std::endl;
                    std::cout << "  Target IP: 0x" << std::hex << query_target_ip << std::dec << std::endl;
                    std::cout << "  Target Port: " << query_target_port << std::endl;
                    std::cout << "  Local IP: 0x" << std::hex << query_local_ip << std::dec << std::endl;
                    std::cout << "  Local Mask: 0x" << std::hex << query_local_mask << std::dec << std::endl;
                    std::cout << "  Local Gateway: 0x" << std::hex << query_local_gateway << std::dec << std::endl;
                } else {
                    std::cout << "[GET_IP_PORT] FAILED or timeout" << std::endl;
                }
                
                std::cout << "=== GET_IP_PORT Test Completed ===\n" << std::endl;
                break;
            }

            case '6': {
                // 停止前一个测试
                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                
                // SET_UART_BAUDRATE 测试
                std::cout << "\n=== SET_UART_BAUDRATE Test ===" << std::endl;
                
                ProtocolMessageBuilder uart_builder;
                
                std::cout << "[SET_UART_BAUDRATE] Setting all UART ports to 9600..." << std::endl;
                if (uart_builder.set_uart_baudrate_sync(&server, 9600, 9600, 9600, 9600, 9600, 9600, 9600, 9600, 5000)) {
                    std::cout << "[SET_UART_BAUDRATE] SUCCESS" << std::endl;
                } else {
                    std::cout << "[SET_UART_BAUDRATE] FAILED or timeout" << std::endl;
                }
                
                std::cout << "=== SET_UART_BAUDRATE Test Completed ===\n" << std::endl;
                break;
            }
            
            case '7': {
                // 停止前一个测试
                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                
                // GET_UART_BAUDRATE 测试
                std::cout << "\n=== GET_UART_BAUDRATE Test ===" << std::endl;
                
                ProtocolMessageBuilder uart_builder;
                uint32_t com232_1 = 0, com485_1 = 0, soc_baud = 0;
                uint32_t com485_2 = 0, com232_2 = 0, com232_3 = 0, com232_4 = 0, rtk_baud = 0;
                
                std::cout << "[GET_UART_BAUDRATE] Querying UART baudrates..." << std::endl;
                if (uart_builder.get_uart_baudrate_sync(&server, com232_1, com485_1, soc_baud, com485_2, com232_2, com232_3, com232_4, rtk_baud, 5000)) {
                    std::cout << "[GET_UART_BAUDRATE] SUCCESS" << std::endl;
                    std::cout << "  COM232_1: " << com232_1 << std::endl;
                    std::cout << "  COM485_1: " << com485_1 << std::endl;
                    std::cout << "  SOC: " << soc_baud << std::endl;
                    std::cout << "  COM485_2: " << com485_2 << std::endl;
                    std::cout << "  COM232_2: " << com232_2 << std::endl;
                    std::cout << "  COM232_3: " << com232_3 << std::endl;
                    std::cout << "  COM232_4: " << com232_4 << std::endl;
                    std::cout << "  RTK: " << rtk_baud << std::endl;
                } else {
                    std::cout << "[GET_UART_BAUDRATE] FAILED or timeout" << std::endl;
                }
                
                std::cout << "=== GET_UART_BAUDRATE Test Completed ===\n" << std::endl;
                break;
            }


            case '8': {
                // GPIO 输出控制切换测试
                std::cout << "\n=== GPIO Output Control Toggle ===" << std::endl;
                
                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                
                ProtocolMessageBuilder gpio_builder;
                
                if (gpio_builder.set_gpio_pout_sync(&server, gpio_toggle, gpio_toggle, gpio_toggle, gpio_toggle, 5000)) {
                    std::cout << "  SUCCESS: GPIO set to " << (gpio_toggle == 0 ? "LOW" : "HIGH") 
                              << " (" << (int)gpio_toggle << ")" << std::endl;
                    gpio_toggle = 1 - gpio_toggle;  // Toggle between 0 and 1
                } else {
                    std::cout << "  FAILED: GPIO control command did not succeed." << std::endl;
                }
                
                std::cout << "=== GPIO Toggle Complete ===\n" << std::endl;
                break;
            }


            case '9': {
                // 停止前一个测试
                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                
                // GET_GPIO_PIN 测试
                std::cout << "\n=== GET_GPIO_PIN Test ===" << std::endl;
                
                ProtocolMessageBuilder gpio_builder;
                uint8_t gpio1_pin = 0, gpio2_pin = 0, gpio3_pin = 0, gpio4_pin = 0;
                uint8_t gpio1_pio = 0, sys_pps = 0;
                
                std::cout << "[GET_GPIO_PIN] Querying GPIO PIN status..." << std::endl;
                if (gpio_builder.get_gpio_pin_sync(&server, gpio1_pin, gpio2_pin, gpio3_pin, gpio4_pin, gpio1_pio, sys_pps, 5000)) {
                    std::cout << "[GET_GPIO_PIN] SUCCESS" << std::endl;
                    std::cout << "  GPIO1_PIN: " << (int)gpio1_pin << std::endl;
                    std::cout << "  GPIO2_PIN: " << (int)gpio2_pin << std::endl;
                    std::cout << "  GPIO3_PIN: " << (int)gpio3_pin << std::endl;
                    std::cout << "  GPIO4_PIN: " << (int)gpio4_pin << std::endl;
                    std::cout << "  GPIO1_PIO: " << (int)gpio1_pio << std::endl;
                    std::cout << "  SYS_PPS: " << (int)sys_pps << std::endl;
                } else {
                    std::cout << "[GET_GPIO_PIN] FAILED or timeout" << std::endl;
                }
                
                std::cout << "=== GET_GPIO_PIN Test Completed ===\n" << std::endl;
                break;
            }


            case '0': {
                // 停止前一个测试
                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                
                // SET_LED_STATUS 测试
                std::cout << "\n=== SET_LED_STATUS Test ===" << std::endl;
                
                ProtocolMessageBuilder led_builder;
                
                std::cout << "[SET_LED_STATUS] Setting LEDs to blink mode (2)..." << std::endl;
                if (led_builder.set_led_status_sync(&server, 2, 2, 2, 5000)) {
                    std::cout << "[SET_LED_STATUS] SUCCESS" << std::endl;
                } else {
                    std::cout << "[SET_LED_STATUS] FAILED or timeout" << std::endl;
                }
                
                std::cout << "=== SET_LED_STATUS Test Completed ===\n" << std::endl;
                break;
            }
            
            case 'w': {
                // 停止前一个测试
                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                
                // GET_LED_STATUS 测试
                std::cout << "\n=== GET_LED_STATUS Test ===" << std::endl;
                
                ProtocolMessageBuilder led_builder;
                uint8_t sys_led = 0, rtk_led = 0, led_4g = 0;
                
                std::cout << "[GET_LED_STATUS] Querying LED status..." << std::endl;
                if (led_builder.get_led_status_sync(&server, sys_led, rtk_led, led_4g, 5000)) {
                    std::cout << "[GET_LED_STATUS] SUCCESS" << std::endl;
                    std::cout << "  SYS_LED: " << (int)sys_led << " (0=off, 1=on, 2=blink)" << std::endl;
                    std::cout << "  RTK_LED: " << (int)rtk_led << " (0=off, 1=on, 2=blink)" << std::endl;
                    std::cout << "  4G_LED: " << (int)led_4g << " (0=off, 1=on, 2=blink)" << std::endl;
                } else {
                    std::cout << "[GET_LED_STATUS] FAILED or timeout" << std::endl;
                }
                
                std::cout << "=== GET_LED_STATUS Test Completed ===\n" << std::endl;
                break;
            }


            case 'e': {
                // 停止前一个测试
                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                
                // SET_CAN_BAUDRATE 测试
                std::cout << "\n=== SET_CAN_BAUDRATE Test ===" << std::endl;
                
                ProtocolMessageBuilder can_baud_builder;

                std::cout << "[SET_CAN_BAUDRATE] Setting all CAN ports to 250K (1)..." << std::endl;
                if (can_baud_builder.set_can_baudrate_sync(&server, 1, 1, 1, 1, 1, 1, 5000)) {
                    std::cout << "[SET_CAN_BAUDRATE] SUCCESS" << std::endl;
                } else {
                    std::cout << "[SET_CAN_BAUDRATE] FAILED or timeout" << std::endl;
                }
                
                std::cout << "=== SET_CAN_BAUDRATE Test Completed ===\n" << std::endl;
                break;
            }
            
            case 'r': {
                // 停止前一个测试
                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                
                // GET_CAN_BAUDRATE 测试
                std::cout << "\n=== GET_CAN_BAUDRATE Test ===" << std::endl;
                
                ProtocolMessageBuilder can_baud_builder;
                uint8_t can0_baud = 0, can1_baud = 0, can2_baud = 0;
                uint8_t can3_baud = 0, can4_baud = 0, can5_baud = 0;
                
                std::cout << "[GET_CAN_BAUDRATE] Querying CAN baudrates..." << std::endl;
                if (can_baud_builder.get_can_baudrate_sync(&server, can0_baud, can1_baud, can2_baud, can3_baud, can4_baud, can5_baud, 5000)) {
                    std::cout << "[GET_CAN_BAUDRATE] SUCCESS" << std::endl;
                    std::cout << "  CAN0: " << (int)can0_baud << " (0=500K, 1=250K, 2=1000K)" << std::endl;
                    std::cout << "  CAN1: " << (int)can1_baud << " (0=500K, 1=250K, 2=1000K)" << std::endl;
                    std::cout << "  CAN2: " << (int)can2_baud << " (0=500K, 1=250K, 2=1000K)" << std::endl;
                    std::cout << "  CAN3: " << (int)can3_baud << " (0=500K, 1=250K, 2=1000K)" << std::endl;
                    std::cout << "  CAN4: " << (int)can4_baud << " (0=500K, 1=250K, 2=1000K)" << std::endl;
                    std::cout << "  CAN5: " << (int)can5_baud << " (0=500K, 1=250K, 2=1000K)" << std::endl;
                } else {
                    std::cout << "[GET_CAN_BAUDRATE] FAILED or timeout" << std::endl;
                }
                
                std::cout << "=== GET_CAN_BAUDRATE Test Completed ===\n" << std::endl;
                break;
            }

            case 't': {
                // CAN过滤器配置测试（单通道模式）
                std::cout << "\n=== CAN Filter Configuration Test (Single-Channel Mode) ===" << std::endl;
                
                ProtocolMessageBuilder filter_builder;

                // 为各个CAN通道分别配置过滤器
                // CAN0: 15个过滤器
                {
                    ProtocolMessageBuilder::CanFilterConfig can0_filters[15] = {
                        {0x11111111, 1, 1, 8, 0},   {0x101, 1, 0, 8, 0},   {0x102, 1, 0, 8, 0},
                        {0x103, 1, 0, 8, 0},   {0x104, 1, 0, 8, 0},   {0x105, 1, 0, 8, 0},
                        {0x106, 1, 0, 8, 0},   {0x107, 1, 0, 8, 0},   {0x108, 1, 0, 8, 0},
                        {0x109, 1, 0, 8, 0},   {0x10A, 1, 0, 8, 0},   {0x10B, 1, 0, 8, 0},
                        {0x10C, 1, 0, 8, 0},   {0x10D, 1, 0, 8, 0},   {0x10E, 1, 0, 8, 0}
                    };
                    
                    std::cout << "Configuring CAN0: 15 filters (ID: 0x100-0x10E)..." << std::endl;
                    if (filter_builder.set_can_filter_sync(&server, 0, can0_filters, 15, 5000)) {
                        std::cout << "  SUCCESS: CAN0 filters configured!" << std::endl;
                    } else {
                        std::cout << "  FAILED: CAN0 filter configuration" << std::endl;
                    }
                }
                
                // CAN1: 13个过滤器
                {
                    ProtocolMessageBuilder::CanFilterConfig can1_filters[13] = {
                        {0x01, 1, 0, 8, 0},   {0x201, 1, 0, 8, 0},   {0x202, 1, 0, 8, 0},
                        {0x203, 1, 0, 8, 0},   {0x204, 1, 0, 8, 0},   {0x205, 1, 0, 8, 0},
                        {0x206, 1, 0, 8, 0},   {0x207, 1, 0, 8, 0},   {0x208, 1, 0, 8, 0},
                        {0x209, 1, 0, 8, 0},   {0x20A, 1, 0, 8, 0},   {0x20B, 1, 0, 8, 0},
                        {0x20C, 1, 0, 8, 0}
                    };
                    
                    std::cout << "Configuring CAN1: 13 filters (ID: 0x200-0x20C)..." << std::endl;
                    if (filter_builder.set_can_filter_sync(&server, 1, can1_filters, 13, 5000)) {
                        std::cout << "  SUCCESS: CAN1 filters configured!" << std::endl;
                    } else {
                        std::cout << "  FAILED: CAN1 filter configuration" << std::endl;
                    }
                }
                
                // CAN2: 13个过滤器
                {
                    ProtocolMessageBuilder::CanFilterConfig can2_filters[13] = {
                        {0x300, 1, 0, 8, 0},   {0x301, 1, 0, 8, 0},   {0x302, 1, 0, 8, 0},
                        {0x303, 1, 0, 8, 0},   {0x304, 1, 0, 8, 0},   {0x305, 1, 0, 8, 0},
                        {0x306, 1, 0, 8, 0},   {0x307, 1, 0, 8, 0},   {0x308, 1, 0, 8, 0},
                        {0x309, 1, 0, 8, 0},   {0x30A, 1, 0, 8, 0},   {0x30B, 1, 0, 8, 0},
                        {0x30C, 1, 0, 8, 0}
                    };
                    
                    std::cout << "Configuring CAN2: 13 filters (ID: 0x300-0x30C)..." << std::endl;
                    if (filter_builder.set_can_filter_sync(&server, 2, can2_filters, 13, 5000)) {
                        std::cout << "  SUCCESS: CAN2 filters configured!" << std::endl;
                    } else {
                        std::cout << "  FAILED: CAN2 filter configuration" << std::endl;
                    }
                }
                
                // CAN3: 6个过滤器
                {
                    ProtocolMessageBuilder::CanFilterConfig can3_filters[6] = {
                        {0x400, 1, 0, 8, 0},   {0x401, 1, 0, 8, 0},   {0x402, 1, 0, 8, 0},
                        {0x403, 1, 0, 8, 0},   {0x404, 1, 0, 8, 0},   {0x405, 1, 0, 8, 0}
                    };
                    
                    std::cout << "Configuring CAN3: 6 filters (ID: 0x400-0x405)..." << std::endl;
                    if (filter_builder.set_can_filter_sync(&server, 3, can3_filters, 6, 5000)) {
                        std::cout << "  SUCCESS: CAN3 filters configured!" << std::endl;
                    } else {
                        std::cout << "  FAILED: CAN3 filter configuration" << std::endl;
                    }
                }
                
                // CAN4: 6个过滤器
                {
                    ProtocolMessageBuilder::CanFilterConfig can4_filters[6] = {
                        {0x500, 1, 0, 8, 0},   {0x501, 1, 0, 8, 0},   {0x502, 1, 0, 8, 0},
                        {0x503, 1, 0, 8, 0},   {0x504, 1, 0, 8, 0},   {0x505, 1, 0, 8, 0}
                    };
                    
                    std::cout << "Configuring CAN4: 6 filters (ID: 0x500-0x505)..." << std::endl;
                    if (filter_builder.set_can_filter_sync(&server, 4, can4_filters, 6, 5000)) {
                        std::cout << "  SUCCESS: CAN4 filters configured!" << std::endl;
                    } else {
                        std::cout << "  FAILED: CAN4 filter configuration" << std::endl;
                    }
                }
                
                // CAN5: 6个过滤器
                {
                    ProtocolMessageBuilder::CanFilterConfig can5_filters[6] = {
                        {0x600, 1, 0, 8, 0},   {0x601, 1, 0, 8, 0},   {0x602, 1, 0, 8, 0},
                        {0x603, 1, 0, 8, 0},   {0x604, 1, 0, 8, 0},   {0x605, 1, 0, 8, 0}
                    };
                    
                    std::cout << "Configuring CAN5: 6 filters (ID: 0x600-0x605)..." << std::endl;
                    if (filter_builder.set_can_filter_sync(&server, 5, can5_filters, 6, 5000)) {
                        std::cout << "  SUCCESS: CAN5 filters configured!" << std::endl;
                    } else {
                        std::cout << "  FAILED: CAN5 filter configuration" << std::endl;
                    }
                }
                
                std::cout << "=== Filter Configuration Complete ===\n" << std::endl;
                break;
            }
            
            case 'y': {
                // CAN过滤器查询测试
                std::cout << "\n=== CAN Filter Query Test (GET_CAN_FILTER) ===" << std::endl;
                std::cout << "Querying CAN filters from all channels..." << std::endl;
                
                ProtocolMessageBuilder filter_builder;
                
                // 查询所有6个CAN通道
                for (uint8_t channel = 0; channel < 6; channel++) {
                    ProtocolMessageBuilder::CanFilterConfig filters[16];  // 每个通道最多16个过滤器
                    uint16_t filter_count = 0;
                    
                    std::cout << "\nQuerying CAN" << (int)channel << "..." << std::endl;
                    
                    if (filter_builder.get_can_filter_sync(&server, channel, filters, filter_count, 3000)) {
                        std::cout << "  SUCCESS: Retrieved " << filter_count << " filters from CAN" 
                                  << (int)channel << std::endl;
                        
                        // 显示每个过滤器的详细信息
                        for (uint16_t i = 0; i < filter_count; i++) {
                            const auto& cfg = filters[i];
                            std::cout << "    Filter " << i << ": ID=0x" << std::hex << cfg.can_id << std::dec
                                      << " DIR=" << (cfg.dir == 0 ? "TX" : "RX")
                                      << " TYPE=" << (cfg.id_type == 0 ? "STD" : "EXT")
                                      << " LEN=" << (int)cfg.data_len
                                      << " FD=" << (cfg.fd_enable == 0 ? "NO" : "YES") << std::endl;
                        }
                    } else {
                        std::cout << "  FAILED: Query CAN" << (int)channel << " filters" << std::endl;
                    }
                }
                
                std::cout << "\n=== Filter Query Complete ===\n" << std::endl;
                break;
            }

            case 'u': {
                // PPS状态切换测试 - 按u交替发送1和0
                std::cout << "\n=== PPS Status Toggle (SET_PPS_STATUS) ===" << std::endl;

                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(300));
                }

                ProtocolMessageBuilder builder;
                if (builder.set_pps_status_sync(&server, pps_status_toggle, 3000)) {
                    std::cout << "  SUCCESS: PPS status set to "
                              << (pps_status_toggle == 0 ? "INPUT" : "OUTPUT") << " (" 
                              << (int)pps_status_toggle << ")" << std::endl;
                    pps_status_toggle = 1 - pps_status_toggle;  // Toggle between 0 and 1
                } else {
                    std::cout << "  FAILED: PPS status command did not succeed." << std::endl;
                }

                std::cout << "=== PPS Toggle Complete ===\n" << std::endl;
                break;
            }

            case 'i': {
                // PPS状态查询测试
                std::cout << "\n=== PPS Status Query (GET_PPS_STATUS) ===" << std::endl;

                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(300));
                }

                ProtocolMessageBuilder builder;
                uint8_t pps_status = 0;

                if (builder.get_pps_status_sync(&server, pps_status, 3000)) {
                    std::cout << "  SUCCESS: PPS status is "
                              << (pps_status == 0 ? "INPUT" : (pps_status == 1 ? "OUTPUT" : "UNKNOWN"))
                              << " (" << (int)pps_status << ")" << std::endl;
                } else {
                    std::cout << "  FAILED: PPS status query did not succeed." << std::endl;
                }

                std::cout << "=== PPS Status Query Complete ===\n" << std::endl;
                break;
            }

            case 'o': {
                // MCU参数复位测试
                std::cout << "\n=== MCU Reset Test (RESET_MCU) ===" << std::endl;
                std::cout << "This will instruct the MCU to reset configuration parameters." << std::endl;

                ProtocolMessageBuilder builder;

                if (builder.reset_mcu_sync(&server, 3000)) {
                    std::cout << "  SUCCESS: Reset command acknowledged by MCU." << std::endl;
                } else {
                    std::cout << "  FAILED: MCU reset command did not succeed." << std::endl;
                }

                std::cout << "=== Reset Command Complete ===\n" << std::endl;
                break;
            }

            case 'p': {
                // MCU关机测试
                std::cout << "\n=== MCU Shutdown Test (SHUTDOWN_MCU) ===" << std::endl;
                std::cout << "This will instruct the MCU to start its power-down sequence." << std::endl;

                ProtocolMessageBuilder builder;

                // 发送关机命令
                if (builder.shutdown_mcu_sync(&server, 3000)) {
                    std::cout << "  SUCCESS: Shutdown command acknowledged by MCU." << std::endl;
                } else {
                    std::cout << "  FAILED: MCU shutdown command did not succeed." << std::endl;
                }

                std::cout << "=== Shutdown Command Complete ===\n" << std::endl;
                break;
            }

            case 'a': {
                // MCU自检测试
                std::cout << "\n=== MCU Self-Test (TEST_MCU) ===" << std::endl;
                std::cout << "Requesting MCU to run hardware diagnostics." << std::endl;

                ProtocolMessageBuilder builder;
                uint8_t test_result = 0xFF;

                if (builder.test_mcu_sync(&server, test_result, 20000)) {
                    std::cout << "  SUCCESS: MCU returned result code " << (int)test_result << "." << std::endl;

                    const char* description = nullptr;
                    switch (test_result) {
                        case 0: description = "All tests passed"; break;
                        case 1: description = "GPIO1 error"; break;
                        case 2: description = "GPIO2 error"; break;
                        case 3: description = "GPIO3 error"; break;
                        case 4: description = "GPIO4 error"; break;
                        case 5: description = "PPS OUT error"; break;
                        case 6: description = "PPS IN error"; break;
                        case 7: description = "UART 1-2 error"; break;
                        case 8: description = "UART 3-4 error"; break;
                        case 9: description = "RS485 1-2 error"; break;
                        case 10: description = "CAN 1-2 error"; break;
                        case 11: description = "CAN 3-4 error"; break;
                        case 12: description = "CAN 5-6 error"; break;
                        default: description = "Unknown result code"; break;
                    }

                    std::cout << "  Detail: " << description << std::endl;
                } else {
                    std::cout << "  FAILED: MCU self-test command did not complete." << std::endl;
                }

                std::cout << "=== Self-Test Complete ===\n" << std::endl;
                break;
            }

            case 'z': {
                // 查询当前APP地址
                std::cout << "\n=== Query APP Partition (QUERY_UPDATE_PARTITION) ===" << std::endl;

                ProtocolMessageBuilder builder;
                uint8_t update_partition = 0xFF;

                if (builder.query_update_partition_sync(&server, update_partition, 3000)) {
                    const char* part_name = (update_partition == 0x00) ? "A" :
                                            (update_partition == 0x01) ? "B" : "UNKNOWN";
                    std::cout << "  SUCCESS: update_partition=0x" << std::hex << std::setw(2)
                              << std::setfill('0') << (int)update_partition << std::dec
                              << " (" << part_name << ")" << std::endl;
                } else {
                    std::cout << "  FAILED: query update partition did not succeed." << std::endl;
                }

                std::cout << "=== Query APP Partition Complete ===\n" << std::endl;
                break;
            }

            case 'x': {
                // 进入升级状态
                std::cout << "\n=== Enter Update State (ENTER_UPDATE_STATE) ===" << std::endl;

                ProtocolMessageBuilder builder;
                uint8_t update_partition = 0x01;   // 0x00=A区, 0x01=B区
                uint32_t total_size = 0x00000640;  // 示例：1600 bytes

                if (builder.enter_update_state_sync(&server, update_partition, total_size, 5000)) {
                    std::cout << "  SUCCESS: enter update state" << std::endl;
                } else {
                    std::cout << "  FAILED: enter update state did not succeed." << std::endl;
                }

                std::cout << "=== Enter Update State Complete ===\n" << std::endl;
                break;
            }

            case 'c': {
                // 擦除flash
                std::cout << "\n=== Erase Flash (ERASE_FLASH) ===" << std::endl;

                ProtocolMessageBuilder builder;
                uint8_t error = 0xFF;

                if (builder.erase_flash_sync(&server, error, 20000)) {
                    std::cout << "  SUCCESS: erase flash finished, error=" << (int)error << std::endl;
                } else {
                    std::cout << "  FAILED: erase flash did not succeed." << std::endl;
                }

                std::cout << "=== Erase Flash Complete ===\n" << std::endl;
                break;
            }

            case 'v': {
                // 发送升级数据
                std::cout << "\n=== Write Update Data (WRITE_UPDATE_DATA) ===" << std::endl;

                ProtocolMessageBuilder builder;
                uint8_t error = 0xFF;
                uint32_t update_addr = 0x00500000; // 示例地址
                uint8_t update_data[1024] = {0};

                memset(update_data, 0xAA, sizeof(update_data));
                if (builder.write_update_data_sync(&server, update_addr, update_data,
                                                   sizeof(update_data), error, 5000)) {
                    std::cout << "  SUCCESS: write update data finished, error=" << (int)error << std::endl;
                } else {
                    std::cout << "  FAILED: write update data did not succeed." << std::endl;
                }

                std::cout << "=== Write Update Data Complete ===\n" << std::endl;
                break;
            }

            case 'b': {
                // 发送升级完成
                std::cout << "\n=== Finish Update (FINISH_UPDATE) ===" << std::endl;

                ProtocolMessageBuilder builder;
                uint8_t error = 0xFF;

                if (builder.finish_update_sync(&server, error, 10000)) {
                    std::cout << "  SUCCESS: finish update returned, error=" << (int)error << std::endl;
                } else {
                    std::cout << "  FAILED: finish update did not succeed." << std::endl;
                }

                std::cout << "=== Finish Update Complete ===\n" << std::endl;
                break;
            }
            
            case 's': {
                // 停止当前运行的测试线程
                if (test_thread && test_thread->joinable()) {
                    test_mode = 0;
                    test_thread->join();
                    delete test_thread;
                    test_thread = nullptr;
                    std::this_thread::sleep_for(std::chrono::milliseconds(300));
                }
                
                std::cout << "\n========== Statistics ==========" << std::endl;
                std::cout << "Total messages received: " << recv_count << std::endl;
                std::cout << "Current test mode: Idle" << std::endl;
                std::cout << "Commands: 1=CAN, 2=RS485, 3=MCU Ver, 4=SET_IP, 5=GET_IP," << std::endl;
                std::cout << "          6=SET_UART, 7=GET_UART, 8=GPIO, 9=GET_GPIO," << std::endl;
                std::cout << "          0=SET_LED, w=GET_LED, e=SET_CAN, r=GET_CAN," << std::endl;
                std::cout << "          t=SET Filter, y=GET Filter, u=Set PPS, i=GET PPS," << std::endl;
                std::cout << "          o=Reset MCU, p=Shutdown MCU, a=Test MCU, z=Query APP, x=Enter Update," << std::endl;
                std::cout << "          c=Erase Flash, v=Write Update Data, b=Finish Update, s=Stats, q=Quit" << std::endl;
                std::cout << "================================\n" << std::endl;
                break;
            }

            case 'q': {
                std::cout << "\nShutting down..." << std::endl;
                running = false;
                test_mode = 0;
                
                // 等待测试线程结束
                if (test_thread && test_thread->joinable()) {
                    test_thread->join();
                    delete test_thread;
                }
                
                // 停止服务器并退出
                server.cxzl_communication_stop();
                CxzlLog::cleanup();
                
                std::cout << "[OK] Demo exited" << std::endl;
                return 0;
            }
            
            default:
                std::cout << "Unknown command. Commands: 1=CAN, 2=RS485, 3=MCU Ver, 4=SET_IP, 5=GET_IP," << std::endl;
                std::cout << "                         6=SET_UART, 7=GET_UART, 8=GPIO, 9=GET_GPIO," << std::endl;
                std::cout << "                         0=SET_LED, w=GET_LED, e=SET_CAN, r=GET_CAN," << std::endl;
                std::cout << "                         t=SET Filter, y=GET Filter, u=Set PPS, i=GET PPS," << std::endl;
                std::cout << "                         o=Reset MCU, p=Shutdown MCU, a=Test MCU, z=Query APP, x=Enter Update," << std::endl;
                std::cout << "                         c=Erase Flash, v=Write Update Data, b=Finish Update, s=Stats, q=Quit" << std::endl;
                break;
        }
    }
    
    // 停止服务器
    server.cxzl_communication_stop();
    CxzlLog::cleanup();
    
    std::cout << "[OK] Demo exited" << std::endl;
    return 0;
}


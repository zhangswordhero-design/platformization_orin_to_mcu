/*
cxzl_log.cpp
日志管理类实现 by wlyin 2025/11/18
*/
#include <iostream>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <filesystem>
#include <cstdio>

#include "cxzl_log.h"

std::string CxzlLog::log_file_path = "/tmp/cxzl_default.log";
LogLevel CxzlLog::current_level = LogLevel::ERROR;
size_t CxzlLog::max_log_size = CxzlLog::DEFAULT_MAX_LOG_SIZE;
bool CxzlLog::console_output = false;  // 默认不输出到控制台
std::mutex CxzlLog::log_mutex;
std::ofstream CxzlLog::log_stream;

void CxzlLog::setLogFile(const std::string& path)
{
    std::lock_guard<std::mutex> lock(log_mutex);
    log_file_path = path;
    std::filesystem::create_directories(std::filesystem::path(path).parent_path());
}

std::string CxzlLog::getLogFile()
{
    std::lock_guard<std::mutex> lock(log_mutex);
    return log_file_path;
}

void CxzlLog::setLogLevel(LogLevel level)
{
    std::lock_guard<std::mutex> lock(log_mutex);
    current_level = level;
}

LogLevel CxzlLog::getLogLevel()
{
    std::lock_guard<std::mutex> lock(log_mutex);
    return current_level;
}

void CxzlLog::setMaxLogSize(size_t max_size)
{
    std::lock_guard<std::mutex> lock(log_mutex);
    max_log_size = max_size;
}

size_t CxzlLog::getMaxLogSize()
{
    std::lock_guard<std::mutex> lock(log_mutex);
    return max_log_size;
}

void CxzlLog::setConsoleOutput(bool enable)
{
    std::lock_guard<std::mutex> lock(log_mutex);
    console_output = enable;
}

bool CxzlLog::getConsoleOutput()
{
    std::lock_guard<std::mutex> lock(log_mutex);
    return console_output;
}

std::string CxzlLog::getTimestamp()
{
    using namespace std::chrono;
    auto now = system_clock::now();
    auto in_time_t = system_clock::to_time_t(now);
    auto ms = duration_cast<milliseconds>(now.time_since_epoch()) % 1000;

    std::ostringstream oss;
    oss << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d %H:%M:%S")
        << "." << std::setfill('0') << std::setw(3) << ms.count();
    return oss.str();
}

const char* CxzlLog::levelToString(LogLevel level)
{
    switch (level)
    {
        case LogLevel::INFO:    return "INFO";
        case LogLevel::DEBUG:   return "DEBUG";
        case LogLevel::WARNING: return "WARNING";
        case LogLevel::ERROR:   return "ERROR";
        default:                return "UNKNOWN";
    }
}

void CxzlLog::rotateLogFile()
{
    // 文件大小超限时，删除后从新开始写
    try {
        if (std::filesystem::exists(log_file_path)) {
            std::filesystem::remove(log_file_path);
            std::cerr << "[LOG] Log file reset due to size limit: " << log_file_path << std::endl;
        }
    } catch (const std::exception& e) {
        std::cerr << "[LOG] Reset failed: " << e.what() << std::endl;
    }
}

void CxzlLog::print(const char* source_file, int lineno,
                    LogLevel level, ErrorCode err,
                    const char* format, ...)
{
    std::lock_guard<std::mutex> lock(log_mutex);

    // 过滤低级别日志
    if (static_cast<int>(level) < static_cast<int>(current_level)) {
        return;
    }

    // 检查日志文件大小，如果超过限制则轮转
    if (std::filesystem::exists(log_file_path)) {
        size_t file_size = std::filesystem::file_size(log_file_path);
        if (file_size > max_log_size) {
            rotateLogFile();
        }
    }

    std::ofstream ofs(log_file_path, std::ios::app);
    if (!ofs.is_open()) {
        std::cerr << "[LOG] Cannot open log file: " << log_file_path << std::endl;
        return;
    }

    char buffer[1024];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    std::string log_line = std::string("[") + getTimestamp() + "] "
                          + "[" + levelToString(level) + "] "
                          + "[" + source_file + ":" + std::to_string(lineno) + "] "
                          + "[ERR " + std::to_string(static_cast<int>(err)) + "] "
                          + buffer;

    // 输出到文件
    ofs << log_line << std::endl;

    // 如果启用了控制台输出，同时输出到 std::cout 或 std::cerr
    if (console_output) {
        if (level == LogLevel::ERROR || level == LogLevel::WARNING) {
            std::cerr << log_line << std::endl;
        } else {
            std::cout << log_line << std::endl;
        }
    }
}

void CxzlLog::initialize(const std::string& path)
{
    setLogFile(path);
    setLogLevel(LogLevel::ERROR);
}

void CxzlLog::cleanup()
{
    std::lock_guard<std::mutex> lock(log_mutex);
    if (log_stream.is_open()) {
        log_stream.close();
    }
}


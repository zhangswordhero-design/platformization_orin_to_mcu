#ifndef CXZL_LOG_H
#define CXZL_LOG_H
#pragma once
#include <string>
#include <fstream>
#include <mutex>
#include <cstdint>
#include <cstdarg>

// 错误码定义
enum class ErrorCode : int
{
    ERR_NONE        =  0,
    ERR_NOMEM       = -1,
    ERR_BADDATA     = -2,
    ERR_SERIAL      = -3,
    ERR_CONNECT     = -4,
    ERR_NEW_THREAD  = -5,
    ERR_OPENFILE    = -6,
    ERR_POLL_FD     = -7,
    ERR_TIMEOUT     = -8,
};

// 日志等级定义
enum class LogLevel : uint8_t
{
    INFO    = 0,
    DEBUG   = 1,
    WARNING = 2,
    ERROR   = 3
};

// 日志管理类
class CxzlLog
{
public:
    // 默认最大日志文件大小（10MB）
    static constexpr size_t DEFAULT_MAX_LOG_SIZE = 10 * 1024 * 1024;
    
    // 设置日志文件路径
    static void setLogFile(const std::string& path);

    // 获取当前日志文件路径
    static std::string getLogFile();

    // 设置日志最低输出等级
    static void setLogLevel(LogLevel level);

    // 获取当前日志输出等级
    static LogLevel getLogLevel();
    
    // 设置最大日志文件大小（字节）
    static void setMaxLogSize(size_t max_size);
    
    // 获取当前最大日志文件大小
    static size_t getMaxLogSize();

    // 设置是否同时输出到控制台
    static void setConsoleOutput(bool enable);

    // 获取当前是否输出到控制台
    static bool getConsoleOutput();
    
    // 打印日志（printf风格）
    static void print(const char* source_file, int lineno,
                      LogLevel level, ErrorCode err,
                      const char* format, ...);
    
    // 快速初始化（设置日志文件并使用 ERROR 级别）
    static void initialize(const std::string& path);
    
    // 清理（关闭日志文件）
    static void cleanup();

private:
    static std::string getTimestamp();
    static const char* levelToString(LogLevel level);
    static void rotateLogFile();  // 日志轮转

    static std::string log_file_path;
    static LogLevel current_level;
    static size_t max_log_size;
    static bool console_output;        // 是否输出到控制台
    static std::mutex log_mutex;
    static std::ofstream log_stream;
};

// 简化调用宏
#define LOG_INFO(err, fmt, ...)   CxzlLog::print(__FILE__, __LINE__, LogLevel::INFO,    err, fmt, ##__VA_ARGS__)
#define LOG_DEBUG(err, fmt, ...)  CxzlLog::print(__FILE__, __LINE__, LogLevel::DEBUG,   err, fmt, ##__VA_ARGS__)
#define LOG_WARNING(err, fmt, ...) CxzlLog::print(__FILE__, __LINE__, LogLevel::WARNING, err, fmt, ##__VA_ARGS__)
#define LOG_ERROR(err, fmt, ...)  CxzlLog::print(__FILE__, __LINE__, LogLevel::ERROR,   err, fmt, ##__VA_ARGS__)

#endif
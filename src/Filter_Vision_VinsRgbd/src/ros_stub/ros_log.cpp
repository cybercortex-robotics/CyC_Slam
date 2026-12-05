// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// The logging behind the ROS_* macros of ros/ros.h: the messages of the VINS-RGBD estimator and feature tracker go
// into the CyC log through cyc_baselines::log_line(), which the CyC side of the filter defines (see BaselineLog.h).

#include "ros/ros.h"

#include <atomic>
#include <cstdarg>
#include <vector>

namespace cyc_vins
{
    namespace
    {
        // Above LogLevel::Error: nothing is written
        constexpr int LOG_OFF = static_cast<int>(cyc_baselines::LogLevel::Error) + 1;

        std::atomic<int> g_MinLevel(static_cast<int>(cyc_baselines::LogLevel::Warn));

        const char* const PREFIX = "[VINS-RGBD] ";
    }

    bool set_log_level(const std::string& _name)
    {
        int level;
        if (_name == "debug")
            level = static_cast<int>(cyc_baselines::LogLevel::Debug);
        else if (_name == "info")
            level = static_cast<int>(cyc_baselines::LogLevel::Info);
        else if (_name == "warn")
            level = static_cast<int>(cyc_baselines::LogLevel::Warn);
        else if (_name == "error")
            level = static_cast<int>(cyc_baselines::LogLevel::Error);
        else if (_name == "off")
            level = LOG_OFF;
        else
            return false;

        g_MinLevel = level;
        return true;
    }

    bool log_enabled(const cyc_baselines::LogLevel _level)
    {
        return static_cast<int>(_level) >= g_MinLevel;
    }

    void log_printf(const cyc_baselines::LogLevel _level, const char* _format, ...)
    {
        std::va_list args;
        va_start(args, _format);

        std::va_list args_size;
        va_copy(args_size, args);
        const int size = std::vsnprintf(nullptr, 0, _format, args_size);
        va_end(args_size);

        std::string text;
        if (size >= 0)
        {
            std::vector<char> buffer(static_cast<size_t>(size) + 1);
            std::vsnprintf(buffer.data(), buffer.size(), _format, args);
            text.assign(buffer.data(), static_cast<size_t>(size));
        }
        else
        {
            text = _format;     // an encoding error: the format string at least says where the message came from
        }
        va_end(args);

        log_text(_level, text);
    }

    // Multi-line text (an Eigen matrix streamed by ROS_*_STREAM) becomes one log line per line, each with its own
    // timestamp and prefix, so that grep finds them all
    void log_text(const cyc_baselines::LogLevel _level, const std::string& _text)
    {
        size_t begin = 0;
        while (begin <= _text.size())
        {
            size_t end = _text.find('\n', begin);
            if (end == std::string::npos)
                end = _text.size();

            if (end > begin)
                cyc_baselines::log_line(_level, PREFIX + _text.substr(begin, end - begin));
            begin = end + 1;
        }
    }
}

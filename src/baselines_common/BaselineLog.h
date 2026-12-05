// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Writing into the CyC log from the algorithm side of a baseline filter.
//
// An adapter and the algorithm behind it include no CyC header (see BaselineTypes.h), so they cannot call spdlog or
// CCycFilterBase::log_info(). log_line() is declared here and defined on the CyC side, in CBaselineFilter.cpp, which
// is part of every baseline filter library. Thread safe: it ends in spdlog.
//
// C++11 clean, and free of CyC and OpenCV headers: an algorithm's own sources may include it (Filter_Vision_VinsRgbd
// routes the ROS_* logging macros of VINS-RGBD through it).

#ifndef CYC_BASELINE_LOG_H_
#define CYC_BASELINE_LOG_H_

#include <string>

namespace cyc_baselines
{
    enum class LogLevel
    {
        Debug = 0,
        Info = 1,
        Warn = 2,
        Error = 3
    };

    // One line into the CyC log, written as it stands (it is not a format string: braces are printed). Debug lines
    // are written at the info level of the core: an adapter writes them only when its own parameter asks for them,
    // which must not also require lowering the log level of the whole core.
    void log_line(LogLevel _level, const std::string& _line);
}

#endif // CYC_BASELINE_LOG_H_

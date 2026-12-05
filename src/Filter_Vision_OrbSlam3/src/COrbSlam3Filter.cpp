// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Baseline filter wrapping ORB-SLAM3. The filter itself is CBaselineFilter (src/baselines_common); the algorithm
// sits behind COrbSlam3Adapter.cpp. This file only gives the library its two CyC entry points and its type name.

#include "CBaselineFilter.h"

#define DYNALO_EXPORT_SYMBOLS
#include <dynalo/symbol_helper.hpp>

static const char* const FILTER_TYPE = "CyC_VISUAL_SLAM_ORBSLAM3_FILTER_TYPE";

DYNALO_EXPORT CyC_FILTER_TYPE DYNALO_CALL getFilterType()
{
    CycDatablockKey key;
    return CBaselineFilter(key, FILTER_TYPE).getFilterType();
}

DYNALO_EXPORT CCycFilterBase* DYNALO_CALL createFilter(const ConfigFilterParameters _params)
{
    return new CBaselineFilter(_params, FILTER_TYPE);
}

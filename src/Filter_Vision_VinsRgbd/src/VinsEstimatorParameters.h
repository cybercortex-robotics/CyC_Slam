// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#ifndef CYC_VINS_ESTIMATOR_PARAMETERS_H_
#define CYC_VINS_ESTIMATOR_PARAMETERS_H_

#include <string>

namespace cyc_vins
{
    // Fills the global parameters of the VINS-RGBD estimator from its YAML configuration file: what
    // readParameters() of vins_estimator/src/parameters.cpp does, without the ROS node handle.
    bool load_estimator_parameters(const std::string& _config_file, std::string& _out_error);
}

#endif // CYC_VINS_ESTIMATOR_PARAMETERS_H_

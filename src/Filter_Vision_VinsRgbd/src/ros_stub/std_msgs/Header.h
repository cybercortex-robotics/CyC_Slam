// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Stand-in for <std_msgs/Header.h>: see ros/ros.h in this folder. The VINS-RGBD estimator keeps one header per
// frame of its window and reads only its timestamp.

#ifndef CYC_VINS_ROS_STUB_STD_MSGS_HEADER_H_
#define CYC_VINS_ROS_STUB_STD_MSGS_HEADER_H_

#include "../ros/ros.h"
#include <string>

namespace std_msgs
{
    struct Header
    {
        Header() : seq(0) {}

        unsigned int    seq;
        ros::Time       stamp;
        std::string     frame_id;
    };
}

#endif // CYC_VINS_ROS_STUB_STD_MSGS_HEADER_H_

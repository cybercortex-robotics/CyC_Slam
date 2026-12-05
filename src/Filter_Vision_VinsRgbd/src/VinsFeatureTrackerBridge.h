// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// The feature tracker of VINS-RGBD behind a plain interface.
//
// The tracker and the estimator are two ROS nodes upstream, and each has its own parameters.h declaring globals
// of the same names with different types (ROW, COL, FOCAL_LENGTH, WINDOW_SIZE, NUM_OF_CAM). Their headers can
// therefore not be included in one translation unit. The bridge keeps the tracker's headers on its side:
// the adapter, which includes the estimator, sees only this file.

#ifndef CYC_VINS_FEATURE_TRACKER_BRIDGE_H_
#define CYC_VINS_FEATURE_TRACKER_BRIDGE_H_

#include <string>
#include <vector>
#include <opencv2/core.hpp>

namespace cyc_vins
{
    // One tracked feature, as the tracker node publishes it to the estimator node
    struct FeaturePoint
    {
        int     id;         // track id
        double  x, y;       // undistorted, on the normalized image plane (z = 1)
        double  u, v;       // pixel
        double  vx, vy;     // velocity on the normalized image plane [1/s]
        double  depth;      // [m], 0 when the sensor has no measurement at the pixel
    };

    class CFeatureTrackerBridge
    {
    public:
        enum Result
        {
            RESTART = -1,   // the image stream jumped: the estimator has to be restarted (the node's "restart" topic)
            NOTHING = 0,    // nothing to hand to the estimator for this image
            FEATURES = 1    // _out_points holds the features of this image
        };

        CFeatureTrackerBridge();
        ~CFeatureTrackerBridge();
        CFeatureTrackerBridge(const CFeatureTrackerBridge&) = delete;
        CFeatureTrackerBridge& operator=(const CFeatureTrackerBridge&) = delete;

        // Reads the tracker parameters and the camera model from the VINS-RGBD configuration file
        bool init(const std::string& _config_file, std::string& _out_error);

        // One image: what img_callback() of feature_tracker_node.cpp does. _gray is CV_8UC1, _depth_mm is CV_16UC1
        // in millimetres registered to it, _t the capture time [s].
        Result process(const cv::Mat& _gray, const cv::Mat& _depth_mm, const double _t, std::vector<FeaturePoint>& _out_points);

    private:
        struct Impl;
        Impl* m_pImpl;
    };
}

#endif // CYC_VINS_FEATURE_TRACKER_BRIDGE_H_

// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Replaces feature_tracker/src/parameters.cpp and feature_tracker_node.cpp of VINS-RGBD: the parameters are read
// without the ROS node handle, and the image callback is reproduced without the ROS messages. The tracking itself
// is upstream's FeatureTracker (feature_tracker.cpp), untouched.
//
// This translation unit and feature_tracker.cpp are compiled with ROW and COL renamed (see CMakeLists.txt): the
// tracker declares them as int, the estimator as double, and both end up in one library.

#include "feature_tracker.h"    // feature_tracker/src/feature_tracker.h, includes the tracker's parameters.h
#include "VinsFeatureTrackerBridge.h"

#include <cmath>
#include <cstring>
#include <new>

// ---- The globals declared in feature_tracker/src/parameters.h
std::string IMAGE_TOPIC;
std::string DEPTH_TOPIC;
std::string IMU_TOPIC;
std::vector<std::string> CAM_NAMES;
std::string FISHEYE_MASK;
int MAX_CNT;
int MIN_DIST;
int WINDOW_SIZE;
int FREQ;
double F_THRESHOLD;
int SHOW_TRACK;
int STEREO_TRACK;
int EQUALIZE;
int ROW;
int COL;
int FOCAL_LENGTH;
int FISHEYE;
bool PUB_THIS_FRAME;

namespace cyc_vins
{
    struct CFeatureTrackerBridge::Impl
    {
        FeatureTracker tracker;     // upstream: trackerData[0]

        // The file-scope state of feature_tracker_node.cpp
        double  first_image_time;
        int     pub_count;
        bool    first_image_flag;
        double  last_image_time;
        bool    init_pub;
    };

    CFeatureTrackerBridge::CFeatureTrackerBridge()
    {
        // Upstream's tracker is a global object, so its plain members start as zero. Same here.
        void* memory = ::operator new(sizeof(Impl));
        std::memset(memory, 0, sizeof(Impl));
        m_pImpl = new (memory) Impl();

        m_pImpl->first_image_time = 0.;
        m_pImpl->pub_count = 1;
        m_pImpl->first_image_flag = true;
        m_pImpl->last_image_time = 0.;
        m_pImpl->init_pub = false;
    }

    CFeatureTrackerBridge::~CFeatureTrackerBridge()
    {
        m_pImpl->~Impl();
        ::operator delete(m_pImpl);
    }

    // readParameters() of feature_tracker/src/parameters.cpp
    bool CFeatureTrackerBridge::init(const std::string& _config_file, std::string& _out_error)
    {
        cv::FileStorage fsSettings(_config_file, cv::FileStorage::READ);
        if (!fsSettings.isOpened())
        {
            _out_error = "cannot open the VINS-RGBD configuration file '" + _config_file + "'";
            return false;
        }

        fsSettings["image_topic"] >> IMAGE_TOPIC;
        fsSettings["depth_topic"] >> DEPTH_TOPIC;
        fsSettings["imu_topic"] >> IMU_TOPIC;
        MAX_CNT = fsSettings["max_cnt"];
        MIN_DIST = fsSettings["min_dist"];
        ROW = fsSettings["image_height"];
        COL = fsSettings["image_width"];
        FREQ = fsSettings["freq"];
        F_THRESHOLD = fsSettings["F_threshold"];
        SHOW_TRACK = fsSettings["show_track"];
        EQUALIZE = fsSettings["equalize"];
        FISHEYE = fsSettings["fisheye"];
        CAM_NAMES.clear();
        CAM_NAMES.push_back(_config_file);

        WINDOW_SIZE = 20;
        STEREO_TRACK = false;
        FOCAL_LENGTH = 460;
        PUB_THIS_FRAME = false;

        if (FREQ == 0)
            FREQ = 100;

        fsSettings.release();

        if (FISHEYE)
        {
            _out_error = "the fisheye mask of VINS-RGBD is not supported by this filter (set fisheye: 0)";
            return false;
        }

        // The camera model is read from the same file (camodocal)
        m_pImpl->tracker.readIntrinsicParameter(CAM_NAMES[0]);
        if (!m_pImpl->tracker.m_camera)
        {
            _out_error = "the camera model could not be read from '" + _config_file + "'";
            return false;
        }

        return true;
    }

    // img_callback() of feature_tracker_node.cpp, for the single camera this build has (NUM_OF_CAM == 1)
    CFeatureTrackerBridge::Result CFeatureTrackerBridge::process(const cv::Mat& _gray, const cv::Mat& _depth_mm, const double _t, std::vector<FeaturePoint>& _out_points)
    {
        Impl& s = *m_pImpl;
        _out_points.clear();

        if (s.first_image_flag)
        {
            s.first_image_flag = false;
            s.first_image_time = _t;
            s.last_image_time = _t;
            return NOTHING;
        }

        // detect unstable camera stream
        if (_t - s.last_image_time > 1.0 || _t < s.last_image_time)
        {
            ROS_WARN("image discontinue! reset the feature tracker!");
            s.first_image_flag = true;
            s.last_image_time = 0;
            s.pub_count = 1;
            return RESTART;
        }
        s.last_image_time = _t;

        // frequency control
        if (std::round(1.0 * s.pub_count / (_t - s.first_image_time)) <= FREQ)
        {
            PUB_THIS_FRAME = true;
            // reset the frequency control
            if (std::fabs(1.0 * s.pub_count / (_t - s.first_image_time) - FREQ) < 0.01 * FREQ)
            {
                s.first_image_time = _t;
                s.pub_count = 0;
            }
        }
        else
            PUB_THIS_FRAME = false;

        s.tracker.readImage(_gray, _depth_mm, _t);

        // newly added points (id -1) get the next global id
        for (unsigned int i = 0;; i++)
        {
            bool completed = false;
            completed |= s.tracker.updateID(i);
            if (!completed)
                break;
        }

        if (!PUB_THIS_FRAME)
            return NOTHING;

        s.pub_count++;

        const std::vector<cv::Point2f>& un_pts = s.tracker.cur_un_pts;
        const std::vector<cv::Point2f>& cur_pts = s.tracker.cur_pts;
        const std::vector<int>& ids = s.tracker.ids;
        const std::vector<cv::Point2f>& pts_velocity = s.tracker.pts_velocity;
        for (unsigned int j = 0; j < ids.size(); j++)
        {
            if (s.tracker.track_cnt[j] > 1)
            {
                FeaturePoint p;
                p.id = ids[j];
                p.x = un_pts[j].x;
                p.y = un_pts[j].y;
                p.u = cur_pts[j].x;
                p.v = cur_pts[j].y;
                p.vx = pts_velocity[j].x;
                p.vy = pts_velocity[j].y;

                // nearest neighbour, in millimetres as the node publishes it; the estimator node divides by 1000
                const int depth_mm = static_cast<int>(_depth_mm.at<unsigned short>(static_cast<int>(std::round(cur_pts[j].y)), static_cast<int>(std::round(cur_pts[j].x))));
                p.depth = depth_mm / 1000.0;

                _out_points.push_back(p);
            }
        }

        // skip the first image; since no optical speed on frist image
        if (!s.init_pub)
        {
            s.init_pub = true;
            _out_points.clear();
            return NOTHING;
        }

        return FEATURES;
    }
}

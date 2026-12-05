// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Adapter between CBaselineFilter and RTAB-Map (https://github.com/introlab/rtabmap, 0.24.2).
// Includes RTAB-Map's headers and no CyC header (see BaselineTypes.h).
//
// The pipeline is the one of RTAB-Map's standalone application, without its event threads:
//   IMU samples  -> orientation filter (complementary filter) -> cached by the odometry (gravity, motion prediction)
//   RGB-D frames -> visual odometry (Odometry::process)        -> pose in the odometry frame, at frame rate
//   every 1 / detection_rate seconds, on a thread of its own   -> Rtabmap::process: graph, loop closures, and the
//                                                                 map correction applied to the published pose
//
// RTAB-Map's base frame is x forward, y left, z up, as the CyC body: the camera and the IMU are given to it with
// their CyC extrinsics, so its poses are body poses directly.
//
// Filter parameters (datablock configuration):
//   slam_type            rgbd_imu (default with an IMU) | rgbd
//   mapping              true (default) | false: odometry only, no loop closure
//   detection_rate       map update rate [Hz], default 1 (RTAB-Map's Rtabmap/DetectionRate)
//   database             file the map database is saved to at shutdown (default: none, the database stays in memory)
//   verbosity            0 debug, 1 info, 2 warning (default), 3 error
//   rtabmap.<Group/Name> any RTAB-Map parameter, e.g. rtabmap.Vis/MaxFeatures = 600, rtabmap.Odom/Strategy = 1,
//                        rtabmap.OdomF2M/BundleAdjustment = 0

#include <rtabmap/core/CameraModel.h>
#include <rtabmap/core/IMU.h>
#include <rtabmap/core/IMUFilter.h>
#include <rtabmap/core/Odometry.h>
#include <rtabmap/core/OdometryInfo.h>
#include <rtabmap/core/Optimizer.h>
#include <rtabmap/core/Parameters.h>
#include <rtabmap/core/Rtabmap.h>
#include <rtabmap/core/SensorData.h>
#include <rtabmap/core/Transform.h>
#include <rtabmap/utilite/ULogger.h>

#include "IBaselineAdapter.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <atomic>
#include <cmath>
#include <condition_variable>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>

namespace
{
    rtabmap::Transform to_transform(const cyc_baselines::Mat4& _m)
    {
        return rtabmap::Transform(
            static_cast<float>(_m[0]), static_cast<float>(_m[1]), static_cast<float>(_m[2]),  static_cast<float>(_m[3]),
            static_cast<float>(_m[4]), static_cast<float>(_m[5]), static_cast<float>(_m[6]),  static_cast<float>(_m[7]),
            static_cast<float>(_m[8]), static_cast<float>(_m[9]), static_cast<float>(_m[10]), static_cast<float>(_m[11]));
    }

    cyc_baselines::Mat4 to_mat4(const rtabmap::Transform& _t)
    {
        const Eigen::Matrix4d m = _t.toEigen4d();
        cyc_baselines::Mat4 out;
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                out[r * 4 + c] = m(r, c);
        return out;
    }

    class CRtabMapAdapter : public cyc_baselines::IAdapter
    {
    public:
        ~CRtabMapAdapter() override { shutdown(); }

        const char* name() const override { return "RTAB-Map"; }

        bool init(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, std::string& _out_error) override;
        bool uses_imu() const override { return m_bImu; }
        bool uses_depth() const override { return true; }
        bool wants_gray() const override { return false; }  // the colour image goes into the map as it is
        bool track(const cyc_baselines::Frame& _frame, const std::vector<cyc_baselines::ImuSample>& _imu, cyc_baselines::Output& _out) override;
        bool map_points(std::vector<double>& _out_xyz_Wa) override;
        void shutdown() override;

    private:
        void mapping_thread();

    private:
        bool    m_bImu = false;
        bool    m_bMapping = true;
        double  m_MapPeriod = 1.;       // [s] between two map updates
        double  m_LastMapTime = -1.;
        int     m_FrameId = 0;

        std::unique_ptr<rtabmap::Odometry>   m_pOdometry;
        std::unique_ptr<rtabmap::IMUFilter>  m_pImuFilter;
        std::unique_ptr<rtabmap::Rtabmap>    m_pRtabmap;
        std::string                          m_DatabasePath;

        rtabmap::CameraModel    m_CameraModel;
        rtabmap::Transform      m_ImuLocalTransform;    // IMU in the base (CyC body) frame
        rtabmap::IMU            m_LastImu;              // latest sample, with its filtered orientation

        // For display: the local feature map of the F2M odometry (odometry frame) of the last frame with a pose,
        // and the map correction its published pose used
        std::map<int, cv::Point3f>  m_LocalMap;
        rtabmap::Transform          m_LocalMapCorrection = rtabmap::Transform::getIdentity();

        // Undistortion, when the calibration has distortion: RTAB-Map works on rectified images
        bool    m_bUndistort = false;
        cv::Mat m_MapX, m_MapY;

        // Map updates run on their own thread, as in RTAB-Map's application: one pending job, the newest wins
        std::thread             m_MapThread;
        std::mutex              m_MapMutex;
        std::condition_variable m_MapCondition;
        bool                    m_bMapThreadRun = false;
        bool                    m_bMapJob = false;
        rtabmap::SensorData     m_MapJobData;
        rtabmap::Transform      m_MapJobPose;
        cv::Mat                 m_MapJobCovariance;
        rtabmap::Transform      m_MapCorrection = rtabmap::Transform::getIdentity();    // map <- odometry
        int                     m_NumLoopClosures = 0;
        int                     m_NumMapNodes = 0;
    };

    bool CRtabMapAdapter::init(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, std::string& _out_error)
    {
        if (!_calib.has_depth)
        {
            _out_error = "RTAB-Map is run on RGB-D here: a depth image is required";
            return false;
        }

        const std::string slam_type = cyc_baselines::param(_params, "slam_type", _calib.has_imu ? "rgbd_imu" : "rgbd");
        if (slam_type != "rgbd_imu" && slam_type != "rgbd")
        {
            _out_error = "unknown slam_type '" + slam_type + "' (rgbd_imu, rgbd)";
            return false;
        }
        m_bImu = (slam_type == "rgbd_imu");
        if (m_bImu && !_calib.has_imu)
        {
            _out_error = "slam_type 'rgbd_imu' needs an IMU";
            return false;
        }

        // ---- Logging
        const int verbosity = cyc_baselines::param_int(_params, "verbosity", 2);
        ULogger::setType(ULogger::kTypeConsole);
        ULogger::setLevel(verbosity <= 0 ? ULogger::kDebug : (verbosity == 1 ? ULogger::kInfo : (verbosity == 2 ? ULogger::kWarning : ULogger::kError)));

        // ---- Parameters: RTAB-Map's defaults, except the two below, then the rtabmap.* parameters of the filter
        rtabmap::ParametersMap parameters;

        // The images are undistorted here before they are handed over
        parameters[rtabmap::Parameters::kRtabmapImagesAlreadyRectified()] = "true";
        // After a tracking loss the odometry restarts from its last pose on the next frame. With the default (0) it
        // would stay lost until someone resets it by hand, which no robot does.
        parameters[rtabmap::Parameters::kOdomResetCountdown()] = "1";

        const rtabmap::ParametersMap& defaults = rtabmap::Parameters::getDefaultParameters();
        const cyc_baselines::Params overrides = cyc_baselines::params_with_prefix(_params, "rtabmap.");
        for (cyc_baselines::Params::const_iterator it = overrides.begin(); it != overrides.end(); ++it)
        {
            if (defaults.find(it->first) == defaults.end())
                std::cerr << "RTAB-Map adapter: unknown parameter '" << it->first << "', passed on anyway" << std::endl;
            parameters[it->first] = it->second;
        }

        // ---- Camera. RTAB-Map takes a rectified pinhole camera; localTransform is the camera in the base frame.
        m_bUndistort = _calib.dist[0] != 0. || _calib.dist[1] != 0. || _calib.dist[2] != 0. || _calib.dist[3] != 0. || _calib.dist[4] != 0.;
        if (m_bUndistort)
        {
            const cv::Mat K = (cv::Mat_<double>(3, 3) << _calib.fx, 0., _calib.cx, 0., _calib.fy, _calib.cy, 0., 0., 1.);
            const cv::Mat D = (cv::Mat_<double>(1, 5) << _calib.dist[0], _calib.dist[1], _calib.dist[2], _calib.dist[3], _calib.dist[4]);
            // Same camera matrix after undistortion: the intrinsics given to RTAB-Map stay those of the calibration
            cv::initUndistortRectifyMap(K, D, cv::Mat(), K, cv::Size(_calib.width, _calib.height), CV_32FC1, m_MapX, m_MapY);
        }

        m_CameraModel = rtabmap::CameraModel(_calib.fx, _calib.fy, _calib.cx, _calib.cy, to_transform(_calib.T_B_C), 0., cv::Size(_calib.width, _calib.height));
        m_ImuLocalTransform = to_transform(_calib.T_B_I);

        // ---- Odometry, IMU orientation filter, mapping
        m_pOdometry.reset(rtabmap::Odometry::create(parameters));
        if (m_pOdometry == nullptr)
        {
            _out_error = "RTAB-Map odometry could not be created";
            return false;
        }

        if (m_bImu)
            m_pImuFilter.reset(rtabmap::IMUFilter::create(rtabmap::IMUFilter::kComplementaryFilter, parameters));

        m_bMapping = cyc_baselines::param_bool(_params, "mapping", true);
        const double detection_rate = cyc_baselines::param_double(_params, "detection_rate", 1.);
        m_MapPeriod = detection_rate > 0. ? 1. / detection_rate : 0.;
        m_DatabasePath = cyc_baselines::param(_params, "database");

        if (m_bMapping)
        {
            m_pRtabmap.reset(new rtabmap::Rtabmap());
            m_pRtabmap->init(parameters, m_DatabasePath);

            m_bMapThreadRun = true;
            m_MapThread = std::thread(&CRtabMapAdapter::mapping_thread, this);
        }

        std::cout << "RTAB-Map adapter: mode " << slam_type << ", mapping " << (m_bMapping ? "on" : "off")
                  << ", g2o " << (rtabmap::Optimizer::isAvailable(rtabmap::Optimizer::kTypeG2O) ? "yes" : "NO")
                  << ", GTSAM " << (rtabmap::Optimizer::isAvailable(rtabmap::Optimizer::kTypeGTSAM) ? "yes" : "no") << std::endl;
        if (!rtabmap::Optimizer::isAvailable(rtabmap::Optimizer::kTypeG2O) && !rtabmap::Optimizer::isAvailable(rtabmap::Optimizer::kTypeGTSAM))
            std::cerr << "RTAB-Map adapter: built without g2o and GTSAM. The odometry runs without local bundle adjustment and the graph "
                         "is optimized with TORO: weaker than RTAB-Map as its authors ship it. Install g2o and rebuild for a fair baseline." << std::endl;

        return true;
    }

    void CRtabMapAdapter::mapping_thread()
    {
        for (;;)
        {
            rtabmap::SensorData data;
            rtabmap::Transform pose;
            cv::Mat covariance;
            {
                std::unique_lock<std::mutex> lock(m_MapMutex);
                m_MapCondition.wait(lock, [this] { return m_bMapJob || !m_bMapThreadRun; });
                if (!m_bMapThreadRun)
                    return;

                data = m_MapJobData;
                pose = m_MapJobPose;
                covariance = m_MapJobCovariance;
                m_bMapJob = false;
            }

            if (m_pRtabmap->process(data, pose, covariance))
            {
                std::lock_guard<std::mutex> lock(m_MapMutex);
                m_MapCorrection = m_pRtabmap->getMapCorrection();
                m_NumMapNodes = m_pRtabmap->getWMSize();
                if (m_pRtabmap->getLoopClosureId() > 0)
                    ++m_NumLoopClosures;
            }
        }
    }

    bool CRtabMapAdapter::track(const cyc_baselines::Frame& _frame, const std::vector<cyc_baselines::ImuSample>& _imu, cyc_baselines::Output& _out)
    {
        if (m_pOdometry == nullptr)
            return false;

        // ---- IMU: orientation from the filter, then cached by the odometry (an IMU-only update returns no pose)
        if (m_bImu)
        {
            for (size_t i = 0; i < _imu.size(); ++i)
            {
                rtabmap::IMU imu(
                    cv::Vec3d(_imu[i].gyro[0], _imu[i].gyro[1], _imu[i].gyro[2]), cv::Mat(),
                    cv::Vec3d(_imu[i].acc[0], _imu[i].acc[1], _imu[i].acc[2]), cv::Mat(),
                    m_ImuLocalTransform);

                // In the base frame, so that the filtered orientation is the one of the base
                imu.convertToBaseFrame();
                m_pImuFilter->update(
                    imu.angularVelocity()[0], imu.angularVelocity()[1], imu.angularVelocity()[2],
                    imu.linearAcceleration()[0], imu.linearAcceleration()[1], imu.linearAcceleration()[2],
                    _imu[i].t);

                double qx, qy, qz, qw;
                m_pImuFilter->getOrientation(qx, qy, qz, qw);
                m_LastImu = rtabmap::IMU(
                    cv::Vec4d(qx, qy, qz, qw), cv::Mat::eye(3, 3, CV_64FC1),
                    imu.angularVelocity(), imu.angularVelocityCovariance(),
                    imu.linearAcceleration(), imu.linearAccelerationCovariance(),
                    imu.localTransform());

                rtabmap::SensorData imu_data(m_LastImu, 0, _imu[i].t);
                m_pOdometry->process(imu_data);
            }
        }

        // ---- Frame
        cv::Mat image = _frame.image;
        cv::Mat depth = _frame.depth;
        if (m_bUndistort)
        {
            cv::remap(_frame.image, image, m_MapX, m_MapY, cv::INTER_LINEAR);
            cv::remap(_frame.depth, depth, m_MapX, m_MapY, cv::INTER_NEAREST);  // no blending of depth with "no measurement"
        }

        rtabmap::SensorData data(image, depth, m_CameraModel, ++m_FrameId, _frame.t);
        if (m_bImu && !m_LastImu.empty())
            data.setIMU(m_LastImu);

        rtabmap::OdometryInfo info;
        const rtabmap::Transform odom_pose = m_pOdometry->process(data, &info);

        // With an IMU the odometry starts from the IMU orientation: its frame has z up. Never redefined afterwards:
        // after a loss the odometry restarts from its last pose, and loop closures enter through the map correction.
        _out.gravity_aligned = m_bImu;
        _out.world_epoch = 0;
        _out.num_map_points = info.localMapSize;
        _out.num_map_matches = info.reg.inliers;

        if (odom_pose.isNull())
        {
            _out.state = cyc_baselines::TRACKING_LOST;
            return true;
        }

        // ---- Map update, at the detection rate
        rtabmap::Transform map_correction = rtabmap::Transform::getIdentity();
        if (m_bMapping)
        {
            std::lock_guard<std::mutex> lock(m_MapMutex);
            map_correction = m_MapCorrection;
            _out.num_keyframes = m_NumMapNodes;

            if (m_LastMapTime < 0. || _frame.t - m_LastMapTime >= m_MapPeriod)
            {
                m_LastMapTime = _frame.t;
                m_MapJobData = data;
                m_MapJobPose = odom_pose;
                const cv::Mat& cov = info.reg.covariance;
                const bool bCovOk = cov.rows == 6 && cov.cols == 6 && cov.type() == CV_64FC1 &&
                                    std::isfinite(cov.at<double>(0, 0)) && cov.at<double>(0, 0) > 0.;
                m_MapJobCovariance = bCovOk ? cov.clone() : cv::Mat::eye(6, 6, CV_64FC1);
                m_bMapJob = true;
                m_MapCondition.notify_one();
            }
        }

        m_LocalMap.swap(info.localMap);     // no copy: info is not used past this point
        m_LocalMapCorrection = map_correction;

        _out.T_Wa_B = to_mat4(map_correction * odom_pose);
        _out.pose_valid = true;
        _out.state = cyc_baselines::TRACKING_OK;
        return true;
    }

    // The odometry's local map, moved into Wa by the same map correction as the published pose
    bool CRtabMapAdapter::map_points(std::vector<double>& _out_xyz_Wa)
    {
        if (m_LocalMap.empty())
            return false;

        const Eigen::Matrix4d T = m_LocalMapCorrection.toEigen4d();
        _out_xyz_Wa.reserve(3 * m_LocalMap.size());
        for (const auto& word : m_LocalMap)
        {
            const Eigen::Vector3d p = T.block<3, 3>(0, 0) * Eigen::Vector3d(word.second.x, word.second.y, word.second.z) + T.block<3, 1>(0, 3);
            _out_xyz_Wa.insert(_out_xyz_Wa.end(), { p.x(), p.y(), p.z() });
        }
        return true;
    }

    void CRtabMapAdapter::shutdown()
    {
        if (m_MapThread.joinable())
        {
            {
                std::lock_guard<std::mutex> lock(m_MapMutex);
                m_bMapThreadRun = false;
            }
            m_MapCondition.notify_one();
            m_MapThread.join();
        }

        if (m_pRtabmap != nullptr)
        {
            std::cout << "RTAB-Map adapter: " << m_NumMapNodes << " nodes in the map, " << m_NumLoopClosures << " loop closures" << std::endl;
            m_pRtabmap->close(!m_DatabasePath.empty());
            m_pRtabmap.reset();
        }

        m_pOdometry.reset();
        m_pImuFilter.reset();
    }
}

namespace cyc_baselines
{
    IAdapter* create_adapter()
    {
        return new CRtabMapAdapter();
    }
}

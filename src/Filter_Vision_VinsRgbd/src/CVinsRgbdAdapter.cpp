// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Adapter between CBaselineFilter and VINS-RGBD (https://github.com/STAR-Center/VINS-RGBD), RGB-D-inertial.
// Includes the estimator's headers and no CyC header (see BaselineTypes.h).
//
// Upstream is two ROS nodes: the feature tracker (KLT tracks with their depth) and the estimator (sliding window
// optimization). Both algorithm classes are used as they are; what is rewritten here is the glue of
// estimator_node.cpp: the pairing of the IMU samples with the feature frames, the interpolation of the IMU at the
// image time, the restart on a stream discontinuity. The loop closure node (pose_graph) is not part of this
// filter: the output is the odometry of the estimator, which is what the VINS-RGBD paper evaluates as VIO.
//
// Filter parameters (datablock configuration):
//   config        a native VINS-RGBD configuration file, used as it is. Without it, one is generated from the CyC
//                 calibration and written to <work_dir>/vins_rgbd.yaml
//   vins.<key>    overrides a key of the generated file, e.g. vins.max_cnt = 150, vins.freq = 10,
//                 vins.estimate_td = 0, vins.rolling_shutter = 1 (with vins.rolling_shutter_tr), vins.acc_n = 0.1
//   log_level     the estimator's and the tracker's own messages in the CyC log, as "[VINS-RGBD] ..." lines:
//                 warn (default), info (initialization stages and their failures, failure detection, one timing
//                 line per estimator frame), debug (also several lines per frame), error, off. See ros_stub/ros/ros.h

#include "estimator.h"      // vins_estimator/src/estimator.h

#include "VinsEstimatorParameters.h"
#include "VinsFeatureTrackerBridge.h"
#include "IBaselineAdapter.h"

#include <algorithm>
#include <cstring>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <new>
#include <map>
#include <sstream>
#include <utility>
#include <vector>

namespace
{
    std::string number(const double _value)
    {
        std::ostringstream s;
        s << std::setprecision(12) << _value;
        std::string out = s.str();
        if (out.find('.') == std::string::npos && out.find('e') == std::string::npos)
            out += ".0";
        return out;
    }

    bool file_exists(const std::string& _path)
    {
        std::ifstream f(_path.c_str());
        return f.good();
    }

    class CVinsRgbdAdapter : public cyc_baselines::IAdapter
    {
    public:
        ~CVinsRgbdAdapter() override { destroy_estimator(); }

        const char* name() const override { return "VINS-RGBD"; }

        bool init(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, std::string& _out_error) override;
        bool uses_imu() const override { return true; }
        bool uses_depth() const override { return true; }
        bool wants_gray() const override { return true; }
        double imu_lookahead() const override;
        bool track(const cyc_baselines::Frame& _frame, const std::vector<cyc_baselines::ImuSample>& _imu, cyc_baselines::Output& _out) override;
        bool map_points(std::vector<double>& _out_xyz_Wa) override;
        void shutdown() override { destroy_estimator(); }

    private:
        bool write_config(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, const std::string& _path) const;
        void destroy_estimator();
        void restart();
        void fill_output(cyc_baselines::Output& _out);
        bool feature_in_world(const FeaturePerId& _feature, Eigen::Vector3d& _out_p_W) const;

    private:
        Estimator*                      m_pEstimator = nullptr;
        cyc_vins::CFeatureTrackerBridge m_Tracker;
        cyc_baselines::Mat4             m_T_I_B = cyc_baselines::mat4_identity();   // CyC body in the IMU frame

        // The state of estimator_node.cpp
        std::deque<cyc_baselines::ImuSample> m_ImuBuf;
        double  m_CurrentTime = -1.;
        double  m_LastImuT = 0.;
        bool    m_bInitFeature = false;

        int     m_Epoch = 0;
        bool    m_bWasInitialized = false;

        // For display, as visualization.cpp's pubPointCloud: the landmarks leaving the window are accumulated
        // (its margin cloud), in the world frame of m_Epoch; map_points() adds those of the window
        static constexpr size_t MAX_MARGIN_CLOUD_POINTS = 100000;
        std::vector<double>     m_MarginCloud_W;    // x y z ...
    };

    // One file for the tracker, the camera model and the estimator, as upstream. The tuning values are those of
    // VINS-RGBD's own RealSense configuration (config/realsense/realsense_color_config.yaml), except the rolling
    // shutter model, which is off unless asked for (the D455 colour and infrared imagers are global shutter).
    bool CVinsRgbdAdapter::write_config(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, const std::string& _path) const
    {
        std::vector<std::pair<std::string, std::string> > entries;
        const auto add = [&entries](const std::string& _key, const std::string& _value) { entries.emplace_back(_key, _value); };

        add("imu_topic", "\"/imu\"");
        add("image_topic", "\"/image\"");
        add("depth_topic", "\"/depth\"");
        add("output_path", "\"" + _calib.work_dir + "\"");

        add("image_width", std::to_string(_calib.width));
        add("image_height", std::to_string(_calib.height));

        add("estimate_extrinsic", "0");

        add("max_cnt", "200");
        add("min_dist", "15");
        add("freq", "10");
        add("F_threshold", "1.0");
        add("show_track", "0");
        add("equalize", "0");
        add("fisheye", "0");

        add("max_solver_time", "0.04");
        add("max_num_iterations", "8");
        add("keyframe_parallax", "10.0");

        add("acc_n", number(_calib.acc_noise));
        add("gyr_n", number(_calib.gyro_noise));
        add("acc_w", number(_calib.acc_walk));
        add("gyr_w", number(_calib.gyro_walk));
        add("g_norm", number(_calib.gravity));

        // The filter already shifted the image timestamps by its own offset: VINS starts from zero and refines
        add("estimate_td", "1");
        add("td", "0.0");

        add("rolling_shutter", "0");
        add("rolling_shutter_tr", "0.033");

        const cyc_baselines::Params overrides = cyc_baselines::params_with_prefix(_params, "vins.");
        for (cyc_baselines::Params::const_iterator it = overrides.begin(); it != overrides.end(); ++it)
        {
            bool bReplaced = false;
            for (size_t i = 0; i < entries.size() && !bReplaced; ++i)
                if (entries[i].first == it->first)
                {
                    entries[i].second = it->second;
                    bReplaced = true;
                }
            if (!bReplaced)
                add(it->first, it->second);
        }

        std::ofstream f(_path.c_str(), std::ios::out | std::ios::trunc);
        if (!f.is_open())
            return false;

        f << "%YAML:1.0\n\n";
        f << "# Generated by Filter_Vision_VinsRgbd from the CyC calibration. Rewritten at every start.\n\n";
        for (size_t i = 0; i < entries.size(); ++i)
            f << entries[i].first << ": " << entries[i].second << "\n";

        // Camera model (camodocal)
        f << "\nmodel_type: PINHOLE\n";
        f << "camera_name: camera\n";
        f << "distortion_parameters:\n";
        f << "   k1: " << number(_calib.dist[0]) << "\n";
        f << "   k2: " << number(_calib.dist[1]) << "\n";
        f << "   p1: " << number(_calib.dist[2]) << "\n";
        f << "   p2: " << number(_calib.dist[3]) << "\n";
        f << "projection_parameters:\n";
        f << "   fx: " << number(_calib.fx) << "\n";
        f << "   fy: " << number(_calib.fy) << "\n";
        f << "   cx: " << number(_calib.cx) << "\n";
        f << "   cy: " << number(_calib.cy) << "\n";

        // Camera pose in the IMU frame: imu^R_cam, imu^T_cam
        const cyc_baselines::Mat4 T_I_C = cyc_baselines::mat4_mul(cyc_baselines::mat4_inv(_calib.T_B_I), _calib.T_B_C);
        f << "\nextrinsicRotation: !!opencv-matrix\n   rows: 3\n   cols: 3\n   dt: d\n   data: [";
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                f << number(T_I_C[r * 4 + c]) << ((r == 2 && c == 2) ? "" : ", ");
        f << "]\n";
        f << "extrinsicTranslation: !!opencv-matrix\n   rows: 3\n   cols: 1\n   dt: d\n   data: ["
          << number(T_I_C[3]) << ", " << number(T_I_C[7]) << ", " << number(T_I_C[11]) << "]\n";

        return f.good();
    }

    bool CVinsRgbdAdapter::init(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, std::string& _out_error)
    {
        if (!_calib.has_imu || !_calib.has_depth)
        {
            _out_error = "VINS-RGBD needs an IMU and a depth image";
            return false;
        }

        m_T_I_B = cyc_baselines::mat4_inv(_calib.T_B_I);

        // Set first: the tracker already logs while it reads its camera model
        std::string log_level = cyc_baselines::param(_params, "log_level", "warn");
        if (!cyc_vins::set_log_level(log_level))
        {
            cyc_baselines::log_line(cyc_baselines::LogLevel::Warn, "VINS-RGBD: unknown log_level '" + log_level +
                "' (debug, info, warn, error, off): warn is used");
            log_level = "warn";
            cyc_vins::set_log_level(log_level);
        }

        std::string config = cyc_baselines::param(_params, "config");
        if (config.empty())
        {
            config = _calib.work_dir + "/vins_rgbd.yaml";
            if (!write_config(_calib, _params, config))
            {
                _out_error = "cannot write the configuration file '" + config + "'";
                return false;
            }
        }
        else if (!file_exists(config))
        {
            _out_error = "configuration file '" + config + "' not found";
            return false;
        }

        if (!cyc_vins::load_estimator_parameters(config, _out_error))
            return false;
        if (!m_Tracker.init(config, _out_error))
            return false;

        // Upstream's estimator is a global object: its constructor relies on the pointers it owns starting as null.
        // The same holds here for memory that is zeroed before the object is built in it.
        destroy_estimator();
        void* memory = Eigen::internal::aligned_malloc(sizeof(Estimator));
        std::memset(memory, 0, sizeof(Estimator));
        m_pEstimator = new (memory) Estimator();
        m_pEstimator->setParameter();

        cyc_baselines::log_line(cyc_baselines::LogLevel::Info, "VINS-RGBD: configuration " + config + ", log_level " + log_level);
        return true;
    }

    void CVinsRgbdAdapter::destroy_estimator()
    {
        if (m_pEstimator == nullptr)
            return;

        m_pEstimator->clearState();
        m_pEstimator->~Estimator();
        Eigen::internal::aligned_free(m_pEstimator);
        m_pEstimator = nullptr;
    }

    // restart_callback() of estimator_node.cpp
    void CVinsRgbdAdapter::restart()
    {
        ROS_WARN("restart the estimator!");
        m_ImuBuf.clear();
        m_pEstimator->clearState();
        m_pEstimator->setParameter();
        m_CurrentTime = -1.;
        m_LastImuT = 0.;
    }

    // The estimator integrates the IMU up to (image time + td) and interpolates the last sample from the one after
    double CVinsRgbdAdapter::imu_lookahead() const
    {
        const double td = (m_pEstimator != nullptr) ? m_pEstimator->td : 0.;
        return std::min(0.1, std::max(0., td) + 0.02);
    }

    void CVinsRgbdAdapter::fill_output(cyc_baselines::Output& _out)
    {
        const bool bInitialized = (m_pEstimator->solver_flag == Estimator::NON_LINEAR);

        // Every (re-)initialization defines a new, gravity-aligned world frame
        if (bInitialized && !m_bWasInitialized)
        {
            ++m_Epoch;
            m_MarginCloud_W.clear();    // its points were in the old frame
        }
        m_bWasInitialized = bInitialized;

        _out.world_epoch = m_Epoch;
        _out.gravity_aligned = true;
        _out.num_map_points = m_pEstimator->f_manager.getFeatureCount();

        if (!bInitialized)
        {
            _out.state = cyc_baselines::TRACKING_NOT_INITIALIZED;
            return;
        }

        // The newest state of the window: IMU pose and velocity in the world frame (what pubOdometry() publishes)
        const Eigen::Matrix3d R = m_pEstimator->Rs[WINDOW_SIZE];
        const Eigen::Vector3d P = m_pEstimator->Ps[WINDOW_SIZE];
        const Eigen::Vector3d V = m_pEstimator->Vs[WINDOW_SIZE];
        const Eigen::Vector3d Ba = m_pEstimator->Bas[WINDOW_SIZE];
        const Eigen::Vector3d Bg = m_pEstimator->Bgs[WINDOW_SIZE];

        cyc_baselines::Mat4 T_W_I = cyc_baselines::mat4_identity();
        for (int r = 0; r < 3; ++r)
        {
            for (int c = 0; c < 3; ++c)
                T_W_I[r * 4 + c] = R(r, c);
            T_W_I[r * 4 + 3] = P(r);
        }

        _out.T_Wa_B = cyc_baselines::mat4_mul(T_W_I, m_T_I_B);
        _out.pose_valid = true;
        _out.state = cyc_baselines::TRACKING_OK;
        _out.has_velocity = true;
        _out.has_bias = true;
        for (int i = 0; i < 3; ++i)
        {
            _out.vel_Wa[i] = V(i);
            _out.bias_acc[i] = Ba(i);
            _out.bias_gyro[i] = Bg(i);
        }
    }

    // A landmark in the world frame, from its first observation: the measured depth when there is one, else the
    // estimated one (as visualization.cpp's pubPointCloud)
    bool CVinsRgbdAdapter::feature_in_world(const FeaturePerId& _feature, Eigen::Vector3d& _out_p_W) const
    {
        if (_feature.feature_per_frame.empty() || _feature.start_frame < 0 || _feature.start_frame > WINDOW_SIZE)
            return false;
        const double depth = _feature.feature_per_frame[0].depth;
        const double z = (depth == 0.) ? _feature.estimated_depth : depth;
        if (!(z > 0.))
            return false;

        const int i = _feature.start_frame;
        const Eigen::Vector3d p_C = _feature.feature_per_frame[0].point * z;
        _out_p_W = m_pEstimator->Rs[i] * (m_pEstimator->ric[0] * p_C + m_pEstimator->tic[0]) + m_pEstimator->Ps[i];
        return _out_p_W.allFinite();
    }

    // The accumulated margin cloud plus the landmarks of the window (pubPointCloud's point_cloud)
    bool CVinsRgbdAdapter::map_points(std::vector<double>& _out_xyz_Wa)
    {
        if (m_pEstimator == nullptr || m_pEstimator->solver_flag != Estimator::NON_LINEAR)
            return false;

        _out_xyz_Wa.insert(_out_xyz_Wa.end(), m_MarginCloud_W.begin(), m_MarginCloud_W.end());
        Eigen::Vector3d p_W;
        for (const FeaturePerId& f : m_pEstimator->f_manager.feature)
        {
            const int used_num = static_cast<int>(f.feature_per_frame.size());
            if (used_num < 2 || f.start_frame >= WINDOW_SIZE - 2 || f.start_frame > WINDOW_SIZE * 3.0 / 4.0 || f.solve_flag != 1)
                continue;
            if (feature_in_world(f, p_W))
                _out_xyz_Wa.insert(_out_xyz_Wa.end(), { p_W.x(), p_W.y(), p_W.z() });
        }
        return !_out_xyz_Wa.empty();
    }

    bool CVinsRgbdAdapter::track(const cyc_baselines::Frame& _frame, const std::vector<cyc_baselines::ImuSample>& _imu, cyc_baselines::Output& _out)
    {
        if (m_pEstimator == nullptr)
            return false;

        // ---- imu_callback(): samples in time order go to the buffer
        for (size_t i = 0; i < _imu.size(); ++i)
        {
            if (_imu[i].t <= m_LastImuT)
                continue;
            m_LastImuT = _imu[i].t;
            m_ImuBuf.push_back(_imu[i]);
        }

        // ---- Feature tracker node. Depth goes in as 16-bit millimetres, the format the node subscribes to.
        cv::Mat depth_mm;
        _frame.depth.convertTo(depth_mm, CV_16UC1, 1000.0);

        std::vector<cyc_vins::FeaturePoint> points;
        const cyc_vins::CFeatureTrackerBridge::Result result = m_Tracker.process(_frame.image, depth_mm, _frame.t, points);

        if (result == cyc_vins::CFeatureTrackerBridge::RESTART)
        {
            restart();
            fill_output(_out);
            return true;
        }

        // The tracker hands only every n-th image to the estimator ("freq"), and never its first result
        if (result == cyc_vins::CFeatureTrackerBridge::NOTHING)
        {
            _out.skipped = true;
            return true;
        }

        // feature_callback(): the first feature message is skipped, it carries no optical flow velocity
        if (!m_bInitFeature)
        {
            m_bInitFeature = true;
            _out.skipped = true;
            return true;
        }

        // ---- getMeasurements(): the IMU samples up to the image time, plus the first one after it
        const double img_t = _frame.t + m_pEstimator->td;
        if (m_ImuBuf.empty() || !(m_ImuBuf.back().t > img_t) || !(m_ImuBuf.front().t < img_t))
        {
            // No IMU data around this image: upstream waits for it, or throws the image away at start-up
            _out.skipped = true;
            return true;
        }

        std::vector<cyc_baselines::ImuSample> imus;
        while (m_ImuBuf.front().t < img_t)
        {
            imus.push_back(m_ImuBuf.front());
            m_ImuBuf.pop_front();
        }
        imus.push_back(m_ImuBuf.front());

        // ---- process(): IMU integration, the last step interpolated at the image time
        double dx = 0, dy = 0, dz = 0, rx = 0, ry = 0, rz = 0;
        for (size_t i = 0; i < imus.size(); ++i)
        {
            const double t = imus[i].t;
            if (t <= img_t)
            {
                if (m_CurrentTime < 0)
                    m_CurrentTime = t;
                const double dt = t - m_CurrentTime;
                m_CurrentTime = t;
                dx = imus[i].acc[0];
                dy = imus[i].acc[1];
                dz = imus[i].acc[2];
                rx = imus[i].gyro[0];
                ry = imus[i].gyro[1];
                rz = imus[i].gyro[2];
                m_pEstimator->processIMU(dt, Eigen::Vector3d(dx, dy, dz), Eigen::Vector3d(rx, ry, rz));
            }
            else
            {
                const double dt_1 = img_t - m_CurrentTime;
                const double dt_2 = t - img_t;
                m_CurrentTime = img_t;
                const double w1 = dt_2 / (dt_1 + dt_2);
                const double w2 = dt_1 / (dt_1 + dt_2);
                dx = w1 * dx + w2 * imus[i].acc[0];
                dy = w1 * dy + w2 * imus[i].acc[1];
                dz = w1 * dz + w2 * imus[i].acc[2];
                rx = w1 * rx + w2 * imus[i].gyro[0];
                ry = w1 * ry + w2 * imus[i].gyro[1];
                rz = w1 * rz + w2 * imus[i].gyro[2];
                m_pEstimator->processIMU(dt_1, Eigen::Vector3d(dx, dy, dz), Eigen::Vector3d(rx, ry, rz));
            }
        }

        // ---- The feature frame, as the node builds it from the tracker's message
        std::map<int, std::vector<std::pair<int, Eigen::Matrix<double, 8, 1> > > > image;
        for (size_t i = 0; i < points.size(); ++i)
        {
            Eigen::Matrix<double, 8, 1> xyz_uv_velocity_depth;
            xyz_uv_velocity_depth << points[i].x, points[i].y, 1.0, points[i].u, points[i].v, points[i].vx, points[i].vy, points[i].depth;
            image[points[i].id].emplace_back(0, xyz_uv_velocity_depth);
        }

        std_msgs::Header header;
        header.stamp = ros::Time(_frame.t);
        header.frame_id = "world";

        m_pEstimator->processImage(image, header);

        fill_output(_out);

        // Display cloud: the landmarks about to be marginalized (pubPointCloud's margin cloud), a few per frame
        if (m_pEstimator->solver_flag == Estimator::NON_LINEAR)
        {
            Eigen::Vector3d p_W;
            for (const FeaturePerId& f : m_pEstimator->f_manager.feature)
                if (f.start_frame == 0 && f.feature_per_frame.size() == 2 && f.solve_flag == 1 && feature_in_world(f, p_W))
                    m_MarginCloud_W.insert(m_MarginCloud_W.end(), { p_W.x(), p_W.y(), p_W.z() });
            if (m_MarginCloud_W.size() > 3 * MAX_MARGIN_CLOUD_POINTS)
                m_MarginCloud_W.erase(m_MarginCloud_W.begin(), m_MarginCloud_W.begin() + 3 * (MAX_MARGIN_CLOUD_POINTS / 10));
        }
        return true;
    }
}

namespace cyc_baselines
{
    IAdapter* create_adapter()
    {
        return new CVinsRgbdAdapter();
    }
}

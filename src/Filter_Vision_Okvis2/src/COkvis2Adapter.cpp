// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Adapter between CBaselineFilter and OKVIS2 (https://github.com/ethz-mrl/okvis2, commit a2ea006), monocular-inertial.
// Includes OKVIS2's headers and no CyC header (see BaselineTypes.h).
//
// OKVIS2 is set up as its own apps do it: a YAML file read by okvis::ViParametersReader, an okvis::ThreadedSlam, and
// its optimised-graph callback for the results. The file is generated from the CyC calibration into the work folder:
// one gray camera and the IMU, with the tuning of OKVIS2's RealSense D435i configuration (config/realsense_D435i.yaml),
// except for:
//   - image_delay 0: the filter has already shifted the image timestamps by time_offset_ms
//   - do_final_ba false: ViSlamBackend::doFinalBa() ends with cv::imshow() calls (debug images of the observations),
//     which open windows at shutdown, or throw when there is no display. Enable it with
//     okvis.estimator_parameters.do_final_ba = true
//   - no display and no segmentation CNN (this build has no LibTorch)
// OKVIS2's reader needs every key and checks their types (an integer is refused where a real is expected), so every
// key is written, and an override is converted to the type of its key.
//
// The depth image is not used. OKVIS2 parses camera_type "+depth" and slam_use "okvis-depth" / "okvis-virtual", but
// no part of its frontend or estimator uses them.
//
// Filter parameters (datablock configuration):
//   slam_type              mono_imu (the only mode)
//   vocab                  the DBoW2 vocabulary small_voc.yml.gz (default: the one of the downloaded source)
//   config                 a native OKVIS2 configuration file, used as it is. Its S frame must be the CyC IMU frame:
//                          the published body pose is T_WS * T_S_B, with T_S_B from the CyC IMU extrinsics
//   okvis.<section>.<key>  overrides a key of the generated file, e.g. okvis.estimator_parameters.enforce_realtime =
//                          false, okvis.frontend_parameters.max_num_keypoints = 600,
//                          okvis.camera_parameters.online_calibration.do_extrinsics = true
//   final_trajectory       file that receives, at shutdown, OKVIS2's trajectory after its last loop-closure
//                          optimisation (and the final BA, if enabled), as TUM body poses. The published poses are the
//                          causal ones.
//   publish_wait_ms        how long track() waits for OKVIS2 to publish the state of a processed frame (default 200)
//   glog_minloglevel       if given, glog's minimum log level for the whole process (0 INFO, 1 WARNING, 2 ERROR).
//                          OKVIS2 logs through glog; the environment variable GLOG_minloglevel does the same.

#include <okvis/ThreadedSlam.hpp>
#include <okvis/ViParametersReader.hpp>

#include <Eigen/Geometry>
#include <glog/logging.h>

#include "IBaselineAdapter.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#ifndef OKVIS2_DEFAULT_VOCABULARY
#define OKVIS2_DEFAULT_VOCABULARY ""
#endif

namespace
{
    // OKVIS2 processes a frame once it holds IMU data up to this long past the frame (imuTemporalOverlap in
    // ThreadedSlam.cpp) [s]
    constexpr double    OKVIS_IMU_OVERLAP_S = 0.02;

    // OKVIS2's IMU input queue holds 500 samples and drops the oldest beyond that, with a warning for each. The first
    // frame comes with every sample since the start of the recording: only the most recent ones are passed on.
    constexpr size_t    MAX_FIRST_IMU_SAMPLES = 400;

    // processFrame() calls per frame: one per frame waiting in OKVIS2's queue, plus the one that finds it empty
    constexpr int       MAX_PROCESS_CALLS = 8;

    // A published state is the one of a frame when their times agree to this [s] (okvis::Time has ns resolution)
    constexpr double    STATE_TIME_TOLERANCE_S = 1e-5;

    // Noise densities of OKVIS2's D435i configuration, for a CyC IMU calibration without them
    constexpr double    DEFAULT_SIGMA_G_C = 0.00278;
    constexpr double    DEFAULT_SIGMA_A_C = 0.0252;
    constexpr double    DEFAULT_SIGMA_GW_C = 0.0008;
    constexpr double    DEFAULT_SIGMA_AW_C = 0.04;
    constexpr double    DEFAULT_GRAVITY = 9.81007;

    // The vocabulary OKVIS2's frontend loads from the folder it is given
    const char* const   VOCABULARY_FILE = "small_voc.yml.gz";

    std::string trim(const std::string& _s)
    {
        const size_t b = _s.find_first_not_of(" \t\r\n");
        if (b == std::string::npos)
            return std::string();
        const size_t e = _s.find_last_not_of(" \t\r\n");
        return _s.substr(b, e - b + 1);
    }

    bool file_exists(const std::string& _path)
    {
        std::ifstream f(_path.c_str());
        return f.good();
    }

    // A real as OKVIS2's reader takes it: with a decimal point ("1" is an integer for cv::FileNode)
    std::string real(const double _value)
    {
        std::ostringstream s;
        s << std::setprecision(12) << _value;
        std::string out = s.str();
        if (out.find('.') == std::string::npos)
        {
            const size_t e = out.find_first_of("eE");
            if (e == std::string::npos)
                out += ".0";
            else
                out.insert(e, ".0");
        }
        return out;
    }

    enum class KeyType { Int, Real, Bool, Raw };

    // One entry of the generated configuration file
    struct Key
    {
        std::string section;        // top-level map: camera_parameters, imu_parameters, ...
        std::string name;           // its key; "online_calibration.do_extrinsics" for a key of a sub-map
        KeyType     type;
        std::string value;          // as written in the file
        bool        fixed = false;  // set by the adapter: not overridable
    };

    // _text written the way a key of type _type is. False if it is not a value of that type.
    bool typed(const KeyType _type, const std::string& _text, std::string& _out)
    {
        const std::string s = trim(_text);
        if (s.empty())
            return false;

        try
        {
            size_t used = 0;
            switch (_type)
            {
                case KeyType::Int:
                {
                    const long long v = std::stoll(s, &used);
                    if (used != s.size())
                        return false;
                    _out = std::to_string(v);
                    return true;
                }
                case KeyType::Real:
                {
                    const double v = std::stod(s, &used);
                    if (used != s.size() || !std::isfinite(v))
                        return false;
                    _out = real(v);
                    return true;
                }
                case KeyType::Bool:
                {
                    std::string l = s;
                    std::transform(l.begin(), l.end(), l.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                    if (l == "true" || l == "1" || l == "yes" || l == "on")
                    {
                        _out = "true";
                        return true;
                    }
                    if (l == "false" || l == "0" || l == "no" || l == "off")
                    {
                        _out = "false";
                        return true;
                    }
                    return false;
                }
                case KeyType::Raw:
                    _out = s;
                    return true;
            }
        }
        catch (...)
        {
        }
        return false;
    }

    class COkvis2Adapter : public cyc_baselines::IAdapter
    {
    public:
        const char* name() const override { return "OKVIS2"; }

        bool init(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, std::string& _out_error) override;
        bool uses_imu() const override { return true; }
        bool uses_depth() const override { return false; }
        bool wants_gray() const override { return true; }
        double imu_lookahead() const override;
        bool track(const cyc_baselines::Frame& _frame, const std::vector<cyc_baselines::ImuSample>& _imu, cyc_baselines::Output& _out) override;
        bool map_points(std::vector<double>& _out_xyz_Wa) override;
        void shutdown() override;

    private:
        // What the adapter keeps of a state OKVIS2 publishes
        struct Published
        {
            double                  t = -1.;            // [s], OKVIS2's time of the state: frame time - image_delay
            uint64_t                id = 0;             // state id, restarts at 1 when OKVIS2 re-initializes its estimator
            okvis::TrackingQuality  quality = okvis::TrackingQuality::Lost;
            cyc_baselines::Mat4     T_W_S = cyc_baselines::mat4_identity();
            double                  v_W[3] = { 0., 0., 0. };
            double                  b_g[3] = { 0., 0., 0. };
            double                  b_a[3] = { 0., 0., 0. };
        };

        bool write_config(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, const std::string& _path, std::string& _out_error) const;
        void on_published(const okvis::State& _state, const okvis::TrackingState& _tracking, const std::shared_ptr<const okvis::MapPointVector>& _landmarks);
        void save_final_trajectory();

    private:
        cyc_baselines::Mat4     m_T_S_B = cyc_baselines::mat4_identity();     // CyC body in OKVIS2's S (the IMU frame)
        double                  m_ImuRate = 200.;       // [Hz]
        double                  m_ImageDelay = 0.;      // [s], OKVIS2's camera_parameters.image_delay
        bool                    m_bFinalBa = false;
        int                     m_PublishWaitMs = 200;
        bool                    m_bImuStarted = false;
        int                     m_Epoch = 0;
        uint64_t                m_LastStateId = 0;
        long long               m_NumOk = 0;
        double                  m_TimeOrigin = 0.;      // t_abs - t of the frames
        std::string             m_FinalTrajectoryPath;
        std::string             m_FinalRawPath;

        // Written by OKVIS2's publishing thread
        std::mutex              m_Mutex;
        std::condition_variable m_Cond;
        Published               m_Latest;
        bool                    m_bHasLatest = false;
        long long               m_NumPublished = 0;
        std::shared_ptr<const okvis::MapPointVector> m_Landmarks;

        // Last member: destroyed first, while the members its threads use (the callback) are still there
        std::unique_ptr<okvis::ThreadedSlam> m_pSlam;
    };

    bool COkvis2Adapter::write_config(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, const std::string& _path, std::string& _out_error) const
    {
        // IMU noise: the CyC calibration as it stands (continuous-time densities for OKVIS2, as for ORB-SLAM3 and
        // OpenVINS), OKVIS2's D435i values where the calibration has none
        const auto density = [](const double _value, const double _default, const char* _name)
        {
            if (std::isfinite(_value) && _value > 0.)
                return _value;
            std::cerr << "OKVIS2 adapter: no " << _name << " in the IMU calibration, " << _default << " is used" << std::endl;
            return _default;
        };
        const double gravity = (std::isfinite(_calib.gravity) && _calib.gravity > 0.) ? _calib.gravity : DEFAULT_GRAVITY;

        std::vector<Key> keys = {
            // Camera: timing and online calibration
            { "camera_parameters", "timestamp_tolerance", KeyType::Real, "0.005" },
            { "camera_parameters", "sync_cameras", KeyType::Raw, "[0]", true },
            { "camera_parameters", "image_delay", KeyType::Real, "0.0" },
            { "camera_parameters", "online_calibration.do_extrinsics", KeyType::Bool, "false" },
            { "camera_parameters", "online_calibration.do_extrinsics_final_ba", KeyType::Bool, "false" },
            { "camera_parameters", "online_calibration.sigma_r", KeyType::Real, "0.01" },
            { "camera_parameters", "online_calibration.sigma_alpha", KeyType::Real, "0.1" },
            { "camera_parameters", "online_calibration.sigma_r_final_ba", KeyType::Real, "0.03" },
            { "camera_parameters", "online_calibration.sigma_alpha_final_ba", KeyType::Real, "0.3" },

            // IMU. S = the CyC IMU frame, so T_BS is the identity
            { "imu_parameters", "use", KeyType::Bool, "true", true },
            { "imu_parameters", "a_max", KeyType::Real, "160.0" },
            { "imu_parameters", "g_max", KeyType::Real, "10.0" },
            { "imu_parameters", "sigma_g_c", KeyType::Real, real(density(_calib.gyro_noise, DEFAULT_SIGMA_G_C, "gyroscope noise")) },
            { "imu_parameters", "sigma_bg", KeyType::Real, "0.03" },
            { "imu_parameters", "sigma_a_c", KeyType::Real, real(density(_calib.acc_noise, DEFAULT_SIGMA_A_C, "accelerometer noise")) },
            { "imu_parameters", "sigma_ba", KeyType::Real, "0.1" },
            { "imu_parameters", "sigma_gw_c", KeyType::Real, real(density(_calib.gyro_walk, DEFAULT_SIGMA_GW_C, "gyroscope random walk")) },
            { "imu_parameters", "sigma_aw_c", KeyType::Real, real(density(_calib.acc_walk, DEFAULT_SIGMA_AW_C, "accelerometer random walk")) },
            { "imu_parameters", "a0", KeyType::Raw, "[0.0, 0.0, 0.0]" },
            { "imu_parameters", "g0", KeyType::Raw, "[0.0, 0.0, 0.0]" },
            { "imu_parameters", "g", KeyType::Real, real(gravity) },
            { "imu_parameters", "T_BS", KeyType::Raw, "[1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]", true },

            // Frontend: BRISK detection and matching
            { "frontend_parameters", "detection_threshold", KeyType::Real, "30.0" },
            { "frontend_parameters", "absolute_threshold", KeyType::Real, "5.0" },
            { "frontend_parameters", "matching_threshold", KeyType::Real, "60.0" },
            { "frontend_parameters", "octaves", KeyType::Int, "0" },
            { "frontend_parameters", "max_num_keypoints", KeyType::Int, "400" },
            { "frontend_parameters", "keyframe_overlap", KeyType::Real, "0.55" },
            { "frontend_parameters", "use_cnn", KeyType::Bool, "false", true },
            { "frontend_parameters", "parallelise_detection", KeyType::Bool, "true" },
            { "frontend_parameters", "num_matching_threads", KeyType::Int, "3" },

            // Estimator: sliding window, loop closure, realtime budget
            { "estimator_parameters", "num_keyframes", KeyType::Int, "5" },
            { "estimator_parameters", "num_loop_closure_frames", KeyType::Int, "5" },
            { "estimator_parameters", "num_imu_frames", KeyType::Int, "3" },
            { "estimator_parameters", "do_loop_closures", KeyType::Bool, "true" },
            { "estimator_parameters", "do_final_ba", KeyType::Bool, "false" },
            { "estimator_parameters", "enforce_realtime", KeyType::Bool, "true" },
            { "estimator_parameters", "realtime_min_iterations", KeyType::Int, "3" },
            { "estimator_parameters", "realtime_max_iterations", KeyType::Int, "10" },
            { "estimator_parameters", "realtime_time_limit", KeyType::Real, "0.04" },
            { "estimator_parameters", "realtime_num_threads", KeyType::Int, "2" },
            { "estimator_parameters", "full_graph_iterations", KeyType::Int, "15" },
            { "estimator_parameters", "full_graph_num_threads", KeyType::Int, "2" },
            { "estimator_parameters", "p_dbow", KeyType::Real, "0.4" },
            { "estimator_parameters", "drift_percentage_heuristic", KeyType::Real, "1.35" },

            // Nothing would show OKVIS2's debug images
            { "output_parameters", "display_matches", KeyType::Bool, "false", true },
            { "output_parameters", "display_overhead", KeyType::Bool, "false", true }
        };

        // okvis.<section>.<key> parameters of the filter
        const cyc_baselines::Params overrides = cyc_baselines::params_with_prefix(_params, "okvis.");
        for (cyc_baselines::Params::const_iterator it = overrides.begin(); it != overrides.end(); ++it)
        {
            const size_t dot = it->first.find('.');
            const std::string section = (dot == std::string::npos) ? std::string() : it->first.substr(0, dot);
            const std::string key_name = (dot == std::string::npos) ? it->first : it->first.substr(dot + 1);

            Key* key = nullptr;
            for (Key& k : keys)
                if (k.section == section && k.name == key_name)
                    key = &k;

            if (key == nullptr)
            {
                _out_error = "unknown setting 'okvis." + it->first + "' (okvis.<section>.<key>, e.g. "
                             "okvis.estimator_parameters.enforce_realtime; the camera itself is changed with a native 'config')";
                return false;
            }
            if (key->fixed)
            {
                _out_error = "'okvis." + it->first + "' is set by the filter and cannot be overridden";
                return false;
            }
            if (!typed(key->type, it->second, key->value))
            {
                _out_error = "'okvis." + it->first + "' = '" + it->second + "' is not a valid value for this key";
                return false;
            }
        }

        std::ofstream f(_path.c_str(), std::ios::out | std::ios::trunc);
        if (!f.is_open())
        {
            _out_error = "cannot write '" + _path + "'";
            return false;
        }

        f << "%YAML:1.0\n";
        f << "# Generated by Filter_Vision_Okvis2 from the CyC calibration. Rewritten at every start.\n";
        f << "# Tuning of OKVIS2's config/realsense_D435i.yaml; one gray camera, no depth.\n\n";

        // ---- The camera. T_SC: camera pose in the IMU frame, p_S = T_SC * p_C
        const cyc_baselines::Mat4 T_S_C = cyc_baselines::mat4_mul(cyc_baselines::mat4_inv(_calib.T_B_I), _calib.T_B_C);

        // With k3 OKVIS2's 8-parameter model, in OpenCV's rational order k1 k2 p1 p2 k3 k4 k5 k6; else the 4-parameter one
        const bool bK3 = (_calib.dist[4] != 0.);

        f << "cameras:\n";
        f << "     - {T_SC:\n        [";
        for (int i = 0; i < 16; ++i)
        {
            f << real(T_S_C[i]);
            if (i == 15)
                f << "],\n";
            else if (i % 4 == 3)
                f << ",\n         ";
            else
                f << ", ";
        }
        f << "        image_dimension: [" << _calib.width << ", " << _calib.height << "],\n";
        f << "        distortion_coefficients: [" << real(_calib.dist[0]) << ", " << real(_calib.dist[1]) << ", "
          << real(_calib.dist[2]) << ", " << real(_calib.dist[3]);
        if (bK3)
            f << ", " << real(_calib.dist[4]) << ", 0.0, 0.0, 0.0";
        f << "],\n";
        f << "        distortion_type: " << (bK3 ? "radialtangential8" : "radialtangential") << ",\n";
        f << "        focal_length: [" << real(_calib.fx) << ", " << real(_calib.fy) << "],\n";
        f << "        principal_point: [" << real(_calib.cx) << ", " << real(_calib.cy) << "],\n";
        f << "        camera_type: gray,\n";
        f << "        slam_use: okvis}\n";

        // ---- The parameter sections, in the order of OKVIS2's own files
        const char* const sections[] = { "camera_parameters", "imu_parameters", "frontend_parameters", "estimator_parameters", "output_parameters" };
        for (const char* section : sections)
        {
            f << "\n" << section << ":\n";
            std::string sub;
            for (const Key& k : keys)
            {
                if (k.section != section)
                    continue;

                const size_t dot = k.name.find('.');
                if (dot == std::string::npos)
                {
                    sub.clear();
                    f << "    " << k.name << ": " << k.value << "\n";
                }
                else
                {
                    const std::string s = k.name.substr(0, dot);
                    if (s != sub)
                    {
                        f << "    " << s << ":\n";
                        sub = s;
                    }
                    f << "        " << k.name.substr(dot + 1) << ": " << k.value << "\n";
                }
            }
        }

        return f.good();
    }

    bool COkvis2Adapter::init(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, std::string& _out_error)
    {
        // ---- Modality
        const std::string slam_type = cyc_baselines::param(_params, "slam_type", "mono_imu");
        if (slam_type != "mono_imu")
        {
            _out_error = "unknown slam_type '" + slam_type + "' (OKVIS2 runs mono_imu only: it does not use the depth image)";
            return false;
        }
        if (!_calib.has_imu)
        {
            _out_error = "OKVIS2 runs monocular-inertial here: an IMU is required";
            return false;
        }

        m_T_S_B = cyc_baselines::mat4_inv(_calib.T_B_I);
        m_ImuRate = (_calib.imu_rate > 1.) ? _calib.imu_rate : 200.;
        m_FinalTrajectoryPath = cyc_baselines::param(_params, "final_trajectory");
        m_FinalRawPath = _calib.work_dir + "/okvis2_final_raw.txt";
        m_PublishWaitMs = std::max(1, cyc_baselines::param_int(_params, "publish_wait_ms", 200));

        // glog is shared by the whole process (Ceres logs through it as well): changed only when asked for
        if (!cyc_baselines::param(_params, "glog_minloglevel").empty())
            FLAGS_minloglevel = cyc_baselines::param_int(_params, "glog_minloglevel", 0);

        // ---- Vocabulary. OKVIS2 is given its folder and loads <folder>/small_voc.yml.gz.
        const std::string vocabulary = cyc_baselines::param(_params, "vocab", OKVIS2_DEFAULT_VOCABULARY);
        const size_t slash = vocabulary.find_last_of('/');
        const std::string vocabulary_dir = (slash == std::string::npos) ? std::string(".") : vocabulary.substr(0, slash);
        const std::string vocabulary_name = (slash == std::string::npos) ? vocabulary : vocabulary.substr(slash + 1);
        if (vocabulary_name != VOCABULARY_FILE || !file_exists(vocabulary))
        {
            _out_error = "DBoW2 vocabulary '" + vocabulary + "' not found. OKVIS2 loads <folder>/" + VOCABULARY_FILE +
                         ": set the 'vocab' parameter to such a file.";
            return false;
        }

        // ---- Configuration
        std::string config = cyc_baselines::param(_params, "config");
        if (config.empty())
        {
            config = _calib.work_dir + "/okvis2.yaml";
            if (!write_config(_calib, _params, config, _out_error))
                return false;
        }
        else if (!file_exists(config))
        {
            _out_error = "configuration file '" + config + "' not found";
            return false;
        }

        okvis::ViParameters parameters;
        try
        {
            okvis::ViParametersReader reader(config);
            if (!reader.getParameters(parameters))
            {
                _out_error = "OKVIS2 could not read '" + config + "'";
                return false;
            }
        }
        catch (const std::exception& e)
        {
            _out_error = "OKVIS2 could not read '" + config + "': " + e.what();
            return false;
        }

        if (!parameters.imu.use)
        {
            _out_error = "'" + config + "' has imu_parameters.use false: this filter runs OKVIS2 monocular-inertial";
            return false;
        }
        if (parameters.nCameraSystem.numCameras() == 0)
        {
            _out_error = "OKVIS2 found no usable camera in '" + config + "' (distortion_type?)";
            return false;
        }
        if (!parameters.nCameraSystem.cameraType(0).isUsed)
        {
            _out_error = "camera 0 of '" + config + "' is not used by OKVIS2 (slam_use)";
            return false;
        }
        if (parameters.nCameraSystem.numCameras() > 1)
            std::cerr << "OKVIS2 adapter: '" << config << "' has " << parameters.nCameraSystem.numCameras()
                      << " cameras; only camera 0 receives images" << std::endl;

        // Also for a native configuration: no display (nothing would show it) and no CNN (no LibTorch in this build)
        parameters.frontend.use_cnn = false;
        parameters.output.display_matches = false;
        parameters.output.display_overhead = false;

        m_ImageDelay = parameters.camera.image_delay;
        m_bFinalBa = parameters.estimator.do_final_ba;

        // ---- The system, as okvis_app_synchronous creates it
        try
        {
            m_pSlam.reset(new okvis::ThreadedSlam(parameters, vocabulary_dir));
        }
        catch (const std::exception& e)
        {
            _out_error = std::string("OKVIS2 could not be created: ") + e.what();
            return false;
        }
        catch (...)
        {
            // DBoW2 throws a std::string when it cannot load the vocabulary
            _out_error = "OKVIS2 could not be created (vocabulary '" + vocabulary + "'?)";
            return false;
        }

        // Non-blocking: in blocking mode addImages() waits until OKVIS2's input queue has room, and only the thread
        // that calls it (the filter's) empties that queue. Nothing is dropped this way either: track() processes each
        // frame before the next one is added.
        m_pSlam->setBlocking(false);

        m_pSlam->setOptimisedGraphCallback(
            [this](const okvis::State& _state, const okvis::TrackingState& _tracking,
                   std::shared_ptr<const okvis::AlignedMap<okvis::StateId, okvis::State>> /*_updated_states*/,
                   std::shared_ptr<const okvis::MapPointVector> _landmarks)
            {
                on_published(_state, _tracking, _landmarks);
            });

        // RPG format: "t[s] x y z qx qy qz qw", converted at shutdown
        if (!m_FinalTrajectoryPath.empty())
            m_pSlam->setFinalTrajectoryCsvFile(m_FinalRawPath, true);

        std::cout << "OKVIS2 adapter: mode " << slam_type << ", configuration " << config << ", vocabulary " << vocabulary
                  << ", final BA " << (m_bFinalBa ? "on" : "off") << std::endl;
        return true;
    }

    // OKVIS2's publishing thread: keeps what track() and map_points() need
    void COkvis2Adapter::on_published(const okvis::State& _state, const okvis::TrackingState& _tracking, const std::shared_ptr<const okvis::MapPointVector>& _landmarks)
    {
        Published p;
        p.t = _state.timestamp.toSec();
        p.id = _state.id.value();
        p.quality = _tracking.trackingQuality;

        const Eigen::Matrix4d T_W_S = _state.T_WS.T();
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                p.T_W_S[r * 4 + c] = T_W_S(r, c);
        for (int i = 0; i < 3; ++i)
        {
            p.v_W[i] = _state.v_W[i];
            p.b_g[i] = _state.b_g[i];
            p.b_a[i] = _state.b_a[i];
        }

        {
            std::lock_guard<std::mutex> lock(m_Mutex);
            m_Latest = p;
            m_bHasLatest = true;
            ++m_NumPublished;
            if (_landmarks != nullptr)
                m_Landmarks = _landmarks;
        }
        m_Cond.notify_all();
    }

    // OKVIS2 processes a frame once it holds IMU data up to (image time - image_delay + 20 ms). Two sample periods
    // more, so that the last sample handed over with the frame lies past that instant.
    double COkvis2Adapter::imu_lookahead() const
    {
        return std::max(0., OKVIS_IMU_OVERLAP_S - m_ImageDelay) + 2. / m_ImuRate;
    }

    bool COkvis2Adapter::track(const cyc_baselines::Frame& _frame, const std::vector<cyc_baselines::ImuSample>& _imu, cyc_baselines::Output& _out)
    {
        if (m_pSlam == nullptr)
            return false;

        m_TimeOrigin = _frame.t_abs - _frame.t;
        _out.gravity_aligned = true;    // OKVIS2's W has z up from the start (initialized from the accelerometer)
        _out.world_epoch = m_Epoch;

        // ---- The IMU samples up to past the frame, then the frame: the order OKVIS2's dataset reader streams them in
        size_t first = 0;
        if (!m_bImuStarted && _imu.size() > MAX_FIRST_IMU_SAMPLES)
            first = _imu.size() - MAX_FIRST_IMU_SAMPLES;
        for (size_t i = first; i < _imu.size(); ++i)
        {
            m_pSlam->addImuMeasurement(okvis::Time(_imu[i].t),
                Eigen::Vector3d(_imu[i].acc[0], _imu[i].acc[1], _imu[i].acc[2]),
                Eigen::Vector3d(_imu[i].gyro[0], _imu[i].gyro[1], _imu[i].gyro[2]));
            m_bImuStarted = true;
        }

        std::map<size_t, cv::Mat> images;
        images[0] = _frame.image;
        m_pSlam->addImages(okvis::Time(_frame.t), images);

        // OKVIS2 stamps the frame, and so its state, with image time - image_delay
        const double t_state = _frame.t - m_ImageDelay;

        // ---- processFrame() until it has nothing left to do, as OKVIS2's apps call it. It detects and matches in this
        // thread and starts the optimisation of the frame on a thread of its own, which the next call, finding no frame
        // queued, joins: when the loop ends, the optimised state is with OKVIS2's publishing thread. A call returning
        // false processed nothing (waiting for IMU data, too few keypoints or matches to initialize yet).
        bool processed = false;
        try
        {
            for (int i = 0; i < MAX_PROCESS_CALLS; ++i)
            {
                if (!m_pSlam->processFrame())
                    break;
                processed = true;
            }
        }
        catch (const std::exception& e)
        {
            std::cerr << "OKVIS2 adapter: processFrame() failed: " << e.what() << std::endl;
            return false;
        }
        catch (...)
        {
            std::cerr << "OKVIS2 adapter: processFrame() failed" << std::endl;
            return false;
        }

        // ---- The state OKVIS2 published for this frame
        Published state;
        bool got = false;
        {
            std::unique_lock<std::mutex> lock(m_Mutex);
            const auto is_this_frame = [this, t_state] { return m_bHasLatest && std::abs(m_Latest.t - t_state) < STATE_TIME_TOLERANCE_S; };
            got = processed ? m_Cond.wait_for(lock, std::chrono::milliseconds(m_PublishWaitMs), is_this_frame) : is_this_frame();
            if (got)
                state = m_Latest;
            if (m_Landmarks != nullptr)
                _out.num_map_points = static_cast<int>(m_Landmarks->size());
        }

        if (!got)
        {
            _out.state = (m_NumOk > 0) ? cyc_baselines::TRACKING_RECENTLY_LOST : cyc_baselines::TRACKING_NOT_INITIALIZED;
            return true;
        }

        // ---- World frame. OKVIS2 clears its estimator when it cannot initialize from the first frames ("Not enough
        // matches"): the state ids restart at 1 and W is set up again from the accelerometer.
        if (m_LastStateId != 0 && state.id <= m_LastStateId)
        {
            ++m_Epoch;
            if (m_NumOk > 0)
                std::cout << "OKVIS2 adapter: estimator re-initialized, new world frame (epoch " << m_Epoch << ")" << std::endl;
        }
        m_LastStateId = state.id;
        _out.world_epoch = m_Epoch;

        // ---- Tracking state. Good: tracks over at least 30 % of the image, Marginal: less, Lost: one match or none per
        // image, the state then follows the IMU. Lost before any tracked frame is the initialization.
        if (state.quality != okvis::TrackingQuality::Lost)
        {
            _out.state = cyc_baselines::TRACKING_OK;
            ++m_NumOk;
        }
        else
        {
            _out.state = (m_NumOk > 0) ? cyc_baselines::TRACKING_RECENTLY_LOST : cyc_baselines::TRACKING_NOT_INITIALIZED;
        }

        // As for inertial ORB-SLAM3: the IMU-propagated pose of a Lost frame is published, the tracking state tells it apart
        _out.pose_valid = (_out.state == cyc_baselines::TRACKING_OK || _out.state == cyc_baselines::TRACKING_RECENTLY_LOST);
        if (!_out.pose_valid)
            return true;

        // ---- Body pose: T_Wa_B = T_WS * T_S_B
        _out.T_Wa_B = cyc_baselines::mat4_mul(state.T_W_S, m_T_S_B);

        // Velocity of the IMU origin; the body origin differs from it by the lever arm times the turn rate
        _out.has_velocity = true;
        _out.has_bias = true;
        for (int i = 0; i < 3; ++i)
        {
            _out.vel_Wa[i] = state.v_W[i];
            _out.bias_acc[i] = state.b_a[i];
            _out.bias_gyro[i] = state.b_g[i];
        }

        return true;
    }

    // The landmarks of the last publication, in W (= Wa of the last pose)
    bool COkvis2Adapter::map_points(std::vector<double>& _out_xyz_Wa)
    {
        std::shared_ptr<const okvis::MapPointVector> landmarks;
        {
            std::lock_guard<std::mutex> lock(m_Mutex);
            landmarks = m_Landmarks;
        }
        if (landmarks == nullptr)
            return false;

        _out_xyz_Wa.reserve(3 * landmarks->size());
        for (const okvis::MapPoint& lm : *landmarks)
        {
            // Homogeneous point; quality 0 for a landmark that is not initialized yet
            const double w = lm.point[3];
            if (lm.quality <= 0. || std::abs(w) < 1e-9)
                continue;
            _out_xyz_Wa.insert(_out_xyz_Wa.end(), { lm.point[0] / w, lm.point[1] / w, lm.point[2] / w });
        }
        return !_out_xyz_Wa.empty();
    }

    // OKVIS2's final trajectory (RPG format: "t[s] x y z qx qy qz qw" of S in W, one line per frame), rewritten as TUM
    // lines with Unix times and CyC body poses
    void COkvis2Adapter::save_final_trajectory()
    {
        std::ifstream in(m_FinalRawPath.c_str());
        std::ofstream out(m_FinalTrajectoryPath.c_str(), std::ios::out | std::ios::trunc);
        if (!in.is_open() || !out.is_open())
        {
            std::cerr << "OKVIS2 adapter: cannot write the final trajectory '" << m_FinalTrajectoryPath << "'" << std::endl;
            return;
        }

        std::string line;
        size_t num_poses = 0;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
                continue;

            std::istringstream s(line);
            double t, x, y, z, qx, qy, qz, qw;
            if (!(s >> t >> x >> y >> z >> qx >> qy >> qz >> qw))
                continue;

            const Eigen::Matrix3d R = Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
            cyc_baselines::Mat4 T_W_S = cyc_baselines::mat4_identity();
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    T_W_S[r * 4 + c] = R(r, c);
            T_W_S[3] = x;
            T_W_S[7] = y;
            T_W_S[11] = z;

            const cyc_baselines::Mat4 T_W_B = cyc_baselines::mat4_mul(T_W_S, m_T_S_B);
            Eigen::Matrix3d R_W_B;
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    R_W_B(r, c) = T_W_B[r * 4 + c];
            const Eigen::Quaterniond q(R_W_B);

            // State time + image_delay: the frame time, which the published trajectory is stamped with
            out << std::fixed << std::setprecision(6) << (t + m_ImageDelay + m_TimeOrigin) << " "
                << std::setprecision(9) << T_W_B[3] << " " << T_W_B[7] << " " << T_W_B[11] << " "
                << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << "\n";
            ++num_poses;
        }

        std::cout << "OKVIS2 adapter: final trajectory with " << num_poses << " poses written to " << m_FinalTrajectoryPath << std::endl;
    }

    void COkvis2Adapter::shutdown()
    {
        if (m_pSlam == nullptr)
            return;

        long long num_published = 0;
        {
            std::lock_guard<std::mutex> lock(m_Mutex);
            num_published = m_NumPublished;
        }

        try
        {
            // Processes what is still queued, waits for the background loop-closure optimisation and imports it
            m_pSlam->stopThreading();

            if (!m_FinalTrajectoryPath.empty() && num_published > 0)
            {
                if (m_bFinalBa)
                {
                    std::cout << "OKVIS2 adapter: final full BA ..." << std::endl;
                    try
                    {
                        m_pSlam->doFinalBa();
                    }
                    catch (const std::exception& e)
                    {
                        // ViSlamBackend::doFinalBa() shows its debug images last, after the BA: without a display that
                        // throws, and the optimized states are kept
                        std::cerr << "OKVIS2 adapter: final BA: " << e.what() << std::endl;
                    }
                }
                m_pSlam->writeFinalTrajectoryCsv();
                save_final_trajectory();
            }
        }
        catch (const std::exception& e)
        {
            std::cerr << "OKVIS2 adapter: shutdown: " << e.what() << std::endl;
        }
        catch (...)
        {
            std::cerr << "OKVIS2 adapter: shutdown failed" << std::endl;
        }

        // Its threads are stopped: the destructor only frees the estimator
        m_pSlam.reset();
    }
}

namespace cyc_baselines
{
    IAdapter* create_adapter()
    {
        return new COkvis2Adapter();
    }
}

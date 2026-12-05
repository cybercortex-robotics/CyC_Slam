// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Adapter between CBaselineFilter and OpenVINS (https://github.com/rpng/open_vins, v2.7), monocular-inertial.
// Includes OpenVINS' headers and no CyC header (see BaselineTypes.h).
//
// OpenVINS is configured the way its own nodes are: an estimator_config.yaml plus the two Kalibr-style files it
// points to. The estimator file is a copy of a template (by default OpenVINS' own RealSense D455 configuration)
// with the keys below forced; the two calibration files are generated from the CyC calibration. All three are
// written to the work folder of the filter.
//
// Filter parameters (datablock configuration):
//   config            template estimator_config.yaml (default: config/rs_d455 of the downloaded source)
//   ov.<key>          overrides a key of the estimator file, e.g. ov.init_dyn_use = true, ov.num_pts = 300,
//                     ov.calib_cam_timeoffset = false
//   ov.imu.<key>      overrides accelerometer_noise_density, accelerometer_random_walk, gyroscope_noise_density or
//                     gyroscope_random_walk of the generated IMU file

#include "core/VioManager.h"
#include "core/VioManagerOptions.h"
#include "state/State.h"
#include "utils/opencv_yaml_parse.h"
#include "utils/print.h"
#include "utils/sensor_data.h"

#include "IBaselineAdapter.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>

#ifndef OPENVINS_DEFAULT_CONFIG
#define OPENVINS_DEFAULT_CONFIG ""
#endif

namespace
{
    std::string trim(const std::string& _s)
    {
        const size_t b = _s.find_first_not_of(" \t\r\n");
        if (b == std::string::npos)
            return std::string();
        const size_t e = _s.find_last_not_of(" \t\r\n");
        return _s.substr(b, e - b + 1);
    }

    std::string number(const double _value)
    {
        std::ostringstream s;
        s << std::setprecision(12) << _value;
        std::string out = s.str();
        // A real must look like one to the YAML reader
        if (out.find('.') == std::string::npos && out.find('e') == std::string::npos)
            out += ".0";
        return out;
    }

    class COpenVinsAdapter : public cyc_baselines::IAdapter
    {
    public:
        const char* name() const override { return "OpenVINS"; }

        bool init(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, std::string& _out_error) override;
        bool uses_imu() const override { return true; }
        bool uses_depth() const override { return false; }
        bool wants_gray() const override { return true; }
        double imu_lookahead() const override;
        bool track(const cyc_baselines::Frame& _frame, const std::vector<cyc_baselines::ImuSample>& _imu, cyc_baselines::Output& _out) override;
        bool map_points(std::vector<double>& _out_xyz_Wa) override;
        void shutdown() override;

    private:
        bool write_estimator_config(const std::string& _template_path, const std::string& _out_path, const cyc_baselines::Params& _params, std::string& _out_error) const;
        bool write_imu_chain(const std::string& _path, const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params) const;
        bool write_imucam_chain(const std::string& _path, const cyc_baselines::Calibration& _calib) const;

    private:
        std::shared_ptr<ov_msckf::VioManager>   m_pVio;
        cyc_baselines::Mat4                     m_T_I_B = cyc_baselines::mat4_identity();   // CyC body in the IMU frame
        double                                  m_TimeOffset = 0.;      // estimated t_imu - t_cam [s]

        // For display: an MSCKF keeps no map. The features each update used (triangulated, in G) are accumulated
        // here, the oldest dropped beyond MAX_MSCKF_CLOUD_POINTS; map_points() adds the current SLAM features.
        static constexpr size_t                 MAX_MSCKF_CLOUD_POINTS = 100000;
        std::vector<double>                     m_MsckfCloud_G;         // x y z ...
    };

    // Copies the template line by line, replacing the value of the keys given and appending those it does not have
    bool COpenVinsAdapter::write_estimator_config(const std::string& _template_path, const std::string& _out_path, const cyc_baselines::Params& _params, std::string& _out_error) const
    {
        std::ifstream in(_template_path.c_str());
        if (!in.is_open())
        {
            _out_error = "estimator configuration template '" + _template_path + "' not found. Set the 'config' parameter.";
            return false;
        }

        // Forced: one camera, no stereo, no ArUco, no mask, and the two generated calibration files
        cyc_baselines::Params keys;
        keys["max_cameras"] = "1";
        keys["use_stereo"] = "false";
        keys["use_aruco"] = "false";
        keys["use_mask"] = "false";
        keys["record_timing_information"] = "false";
        keys["save_total_state"] = "false";
        keys["relative_config_imu"] = "\"kalibr_imu_chain.yaml\"";
        keys["relative_config_imucam"] = "\"kalibr_imucam_chain.yaml\"";

        // ov.<key> parameters of the filter (ov.imu.* belong to the IMU file)
        const cyc_baselines::Params overrides = cyc_baselines::params_with_prefix(_params, "ov.");
        for (cyc_baselines::Params::const_iterator it = overrides.begin(); it != overrides.end(); ++it)
            if (it->first.compare(0, 4, "imu.") != 0)
                keys[it->first] = it->second;

        std::ofstream out(_out_path.c_str(), std::ios::out | std::ios::trunc);
        if (!out.is_open())
        {
            _out_error = "cannot write '" + _out_path + "'";
            return false;
        }

        std::string line;
        while (std::getline(in, line))
        {
            const std::string t = trim(line);
            const size_t colon = t.find(':');
            if (!t.empty() && t[0] != '#' && t[0] != '%' && colon != std::string::npos)
            {
                const std::string key = trim(t.substr(0, colon));
                const cyc_baselines::Params::iterator it = keys.find(key);
                if (it != keys.end())
                {
                    out << key << ": " << it->second << " # set by Filter_Vision_OpenVins\n";
                    keys.erase(it);
                    continue;
                }
            }
            out << line << "\n";
        }

        for (cyc_baselines::Params::const_iterator it = keys.begin(); it != keys.end(); ++it)
            out << it->first << ": " << it->second << " # set by Filter_Vision_OpenVins\n";

        return out.good();
    }

    bool COpenVinsAdapter::write_imu_chain(const std::string& _path, const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params) const
    {
        const cyc_baselines::Params imu = cyc_baselines::params_with_prefix(_params, "ov.imu.");

        std::ofstream f(_path.c_str(), std::ios::out | std::ios::trunc);
        if (!f.is_open())
            return false;

        const char* identity3 =
            "    - [ 1.0, 0.0, 0.0 ]\n"
            "    - [ 0.0, 1.0, 0.0 ]\n"
            "    - [ 0.0, 0.0, 1.0 ]\n";

        f << "%YAML:1.0\n\n";
        f << "# Generated by Filter_Vision_OpenVins from the CyC IMU calibration. Rewritten at every start.\n\n";
        f << "imu0:\n";
        f << "  T_i_b:\n"
             "    - [1.0, 0.0, 0.0, 0.0]\n"
             "    - [0.0, 1.0, 0.0, 0.0]\n"
             "    - [0.0, 0.0, 1.0, 0.0]\n"
             "    - [0.0, 0.0, 0.0, 1.0]\n";
        f << "  accelerometer_noise_density: " << cyc_baselines::param(imu, "accelerometer_noise_density", number(_calib.acc_noise)) << "\n";
        f << "  accelerometer_random_walk: "   << cyc_baselines::param(imu, "accelerometer_random_walk", number(_calib.acc_walk)) << "\n";
        f << "  gyroscope_noise_density: "     << cyc_baselines::param(imu, "gyroscope_noise_density", number(_calib.gyro_noise)) << "\n";
        f << "  gyroscope_random_walk: "       << cyc_baselines::param(imu, "gyroscope_random_walk", number(_calib.gyro_walk)) << "\n";
        f << "  rostopic: /imu\n";
        f << "  time_offset: 0.0\n";
        f << "  update_rate: " << number(_calib.imu_rate) << "\n";
        f << "  model: \"kalibr\"\n";
        f << "  Tw:\n" << identity3;
        f << "  R_IMUtoGYRO:\n" << identity3;
        f << "  Ta:\n" << identity3;
        f << "  R_IMUtoACC:\n" << identity3;
        f << "  Tg:\n"
             "    - [ 0.0, 0.0, 0.0 ]\n"
             "    - [ 0.0, 0.0, 0.0 ]\n"
             "    - [ 0.0, 0.0, 0.0 ]\n";

        return f.good();
    }

    bool COpenVinsAdapter::write_imucam_chain(const std::string& _path, const cyc_baselines::Calibration& _calib) const
    {
        std::ofstream f(_path.c_str(), std::ios::out | std::ios::trunc);
        if (!f.is_open())
            return false;

        // Camera pose in the IMU frame: p_I = T_imu_cam * p_C
        const cyc_baselines::Mat4 T_I_C = cyc_baselines::mat4_mul(cyc_baselines::mat4_inv(_calib.T_B_I), _calib.T_B_C);

        f << "%YAML:1.0\n\n";
        f << "# Generated by Filter_Vision_OpenVins from the CyC camera and IMU calibrations. Rewritten at every start.\n\n";
        f << "cam0:\n";
        f << "  T_imu_cam:\n";
        for (int r = 0; r < 4; ++r)
            f << "    - [" << number(T_I_C[r * 4 + 0]) << ", " << number(T_I_C[r * 4 + 1]) << ", " << number(T_I_C[r * 4 + 2]) << ", " << number(T_I_C[r * 4 + 3]) << "]\n";
        f << "  cam_overlaps: []\n";
        f << "  camera_model: pinhole\n";
        f << "  distortion_coeffs: [" << number(_calib.dist[0]) << ", " << number(_calib.dist[1]) << ", " << number(_calib.dist[2]) << ", " << number(_calib.dist[3]) << "]\n";
        f << "  distortion_model: radtan\n";
        f << "  intrinsics: [" << number(_calib.fx) << ", " << number(_calib.fy) << ", " << number(_calib.cx) << ", " << number(_calib.cy) << "]\n";
        f << "  resolution: [" << _calib.width << ", " << _calib.height << "]\n";
        f << "  rostopic: /image\n";
        // The filter already shifted the image timestamps by its own offset: OpenVINS starts from zero and refines
        f << "  timeshift_cam_imu: 0.0\n";

        return f.good();
    }

    bool COpenVinsAdapter::init(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, std::string& _out_error)
    {
        if (!_calib.has_imu)
        {
            _out_error = "OpenVINS is visual-inertial: an IMU is required";
            return false;
        }

        m_T_I_B = cyc_baselines::mat4_inv(_calib.T_B_I);

        // ---- The three configuration files
        const std::string template_path = cyc_baselines::param(_params, "config", OPENVINS_DEFAULT_CONFIG);
        const std::string config_path = _calib.work_dir + "/estimator_config.yaml";
        if (!write_estimator_config(template_path, config_path, _params, _out_error))
            return false;
        if (!write_imu_chain(_calib.work_dir + "/kalibr_imu_chain.yaml", _calib, _params) ||
            !write_imucam_chain(_calib.work_dir + "/kalibr_imucam_chain.yaml", _calib))
        {
            _out_error = "cannot write the calibration files into '" + _calib.work_dir + "'";
            return false;
        }

        // ---- As run_subscribe_msckf.cpp sets the system up
        auto parser = std::make_shared<ov_core::YamlParser>(config_path);

        std::string verbosity = "INFO";
        parser->parse_config("verbosity", verbosity);
        ov_core::Printer::setPrintLevel(verbosity);

        ov_msckf::VioManagerOptions params;
        params.print_and_load(parser);
        params.use_multi_threading_subs = false;

        if (!parser->successful())
        {
            _out_error = "OpenVINS could not read all its parameters from '" + config_path + "' (see its messages above)";
            return false;
        }

        m_pVio = std::make_shared<ov_msckf::VioManager>(params);

        std::cout << "OpenVINS adapter: template " << template_path << ", configuration " << config_path << std::endl;
        return true;
    }

    // OpenVINS propagates the state to (image time + estimated offset) and needs an IMU sample past that instant,
    // as its ROS node waits for one before it processes an image
    double COpenVinsAdapter::imu_lookahead() const
    {
        return std::min(0.1, std::max(0., m_TimeOffset) + 0.02);
    }

    bool COpenVinsAdapter::track(const cyc_baselines::Frame& _frame, const std::vector<cyc_baselines::ImuSample>& _imu, cyc_baselines::Output& _out)
    {
        if (m_pVio == nullptr)
            return false;

        for (size_t i = 0; i < _imu.size(); ++i)
        {
            ov_core::ImuData imu;
            imu.timestamp = _imu[i].t;
            imu.wm << _imu[i].gyro[0], _imu[i].gyro[1], _imu[i].gyro[2];
            imu.am << _imu[i].acc[0], _imu[i].acc[1], _imu[i].acc[2];
            m_pVio->feed_measurement_imu(imu);
        }

        // One gray image of camera 0, with an empty mask (as ROS1Visualizer::callback_monocular builds it)
        ov_core::CameraData camera;
        camera.timestamp = _frame.t;
        camera.sensor_ids.push_back(0);
        camera.images.push_back(_frame.image.clone());
        camera.masks.push_back(cv::Mat::zeros(_frame.image.rows, _frame.image.cols, CV_8UC1));
        m_pVio->feed_measurement_camera(camera);

        _out.gravity_aligned = true;    // the global frame of OpenVINS is gravity aligned from its initialization
        _out.world_epoch = 0;           // and is never redefined

        if (!m_pVio->initialized())
        {
            _out.state = cyc_baselines::TRACKING_NOT_INITIALIZED;
            return true;
        }

        const std::shared_ptr<ov_msckf::State> state = m_pVio->get_state();
        m_TimeOffset = state->_calib_dt_CAMtoIMU->value()(0);

        // The state is at this image's time only if the update went through (it does not when the IMU data could
        // not be selected, or on a zero-velocity update of an earlier time)
        if (std::abs(state->_timestamp - _frame.t) > 1e-6)
        {
            _out.state = cyc_baselines::TRACKING_RECENTLY_LOST;
            return true;
        }

        // IMU pose in the global frame: R_GtoI (JPL) and p_IinG
        const Eigen::Matrix3d R_ItoG = state->_imu->Rot().transpose();
        const Eigen::Vector3d p_IinG = state->_imu->pos();
        const Eigen::Vector3d v_IinG = state->_imu->vel();
        const Eigen::Vector3d bg = state->_imu->bias_g();
        const Eigen::Vector3d ba = state->_imu->bias_a();

        cyc_baselines::Mat4 T_G_I = cyc_baselines::mat4_identity();
        for (int r = 0; r < 3; ++r)
        {
            for (int c = 0; c < 3; ++c)
                T_G_I[r * 4 + c] = R_ItoG(r, c);
            T_G_I[r * 4 + 3] = p_IinG(r);
        }

        _out.T_Wa_B = cyc_baselines::mat4_mul(T_G_I, m_T_I_B);
        _out.pose_valid = true;
        _out.state = cyc_baselines::TRACKING_OK;

        // Velocity of the IMU origin; the body origin differs from it by the lever arm times the turn rate
        _out.has_velocity = true;
        _out.has_bias = true;
        for (int i = 0; i < 3; ++i)
        {
            _out.vel_Wa[i] = v_IinG(i);
            _out.bias_acc[i] = ba(i);
            _out.bias_gyro[i] = bg(i);
        }

        _out.num_map_points = static_cast<int>(m_pVio->get_features_SLAM().size());

        const std::vector<Eigen::Vector3d> msckf = m_pVio->get_good_features_MSCKF();
        _out.num_map_matches = static_cast<int>(msckf.size());

        // Display cloud (a few tens of points per frame)
        for (const Eigen::Vector3d& p : msckf)
            m_MsckfCloud_G.insert(m_MsckfCloud_G.end(), { p.x(), p.y(), p.z() });
        if (m_MsckfCloud_G.size() > 3 * MAX_MSCKF_CLOUD_POINTS)
            m_MsckfCloud_G.erase(m_MsckfCloud_G.begin(), m_MsckfCloud_G.begin() + 3 * (MAX_MSCKF_CLOUD_POINTS / 10));

        return true;
    }

    // The accumulated MSCKF features plus the SLAM features in the state now, all in G (= Wa, never redefined)
    bool COpenVinsAdapter::map_points(std::vector<double>& _out_xyz_Wa)
    {
        if (m_pVio == nullptr || !m_pVio->initialized())
            return false;

        const std::vector<Eigen::Vector3d> slam = m_pVio->get_features_SLAM();
        _out_xyz_Wa.reserve(m_MsckfCloud_G.size() + 3 * slam.size());
        _out_xyz_Wa.insert(_out_xyz_Wa.end(), m_MsckfCloud_G.begin(), m_MsckfCloud_G.end());
        for (const Eigen::Vector3d& p : slam)
            _out_xyz_Wa.insert(_out_xyz_Wa.end(), { p.x(), p.y(), p.z() });
        return !_out_xyz_Wa.empty();
    }

    void COpenVinsAdapter::shutdown()
    {
        if (m_pVio != nullptr)
            std::cout << "OpenVINS adapter: final camera-IMU time offset estimate " << m_TimeOffset * 1e3 << " ms" << std::endl;
        m_pVio.reset();
    }
}

namespace cyc_baselines
{
    IAdapter* create_adapter()
    {
        return new COpenVinsAdapter();
    }
}

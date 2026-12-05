// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Adapter between CBaselineFilter and ORB-SLAM3 (https://github.com/UZ-SLAMLab/ORB_SLAM3, v1.0-release).
// Includes ORB-SLAM3's headers and no CyC header (see BaselineTypes.h).
//
// Filter parameters (datablock configuration):
//   slam_type         rgbd_imu (default with an IMU) | rgbd | mono_imu | mono
//   vocab             ORB vocabulary in ORB-SLAM3's text format (default: the one downloaded with the source)
//   settings          a native ORB-SLAM3 settings file, used as it is. Without it, the settings are generated from
//                     the CyC calibration and written to <work_dir>/orbslam3.yaml
//   orb.<Key>         overrides a key of the generated settings, e.g. orb.ORBextractor.nFeatures = 1000,
//                     orb.loopClosing = 0. Real-valued keys must be written with a decimal point.
//   final_trajectory  file that receives, at shutdown, ORB-SLAM3's own trajectory after all its optimizations
//                     (TUM format, body poses). The published poses are the causal ones a robot would get.

#include "System.h"
#include "Map.h"
#include "MapPoint.h"

#include "IBaselineAdapter.h"

#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <thread>
#include <utility>

#ifndef ORBSLAM3_DEFAULT_VOCABULARY
#define ORBSLAM3_DEFAULT_VOCABULARY ""
#endif

namespace
{
    std::string yaml_real(const double _value)
    {
        // Always with a decimal point: ORB-SLAM3's settings reader rejects an integer where it expects a real
        std::ostringstream s;
        s << std::fixed << std::setprecision(10) << _value;
        return s.str();
    }

    bool file_exists(const std::string& _path)
    {
        std::ifstream f(_path.c_str());
        return f.good();
    }

    cyc_baselines::Mat4 to_mat4(const Eigen::Matrix4f& _m)
    {
        cyc_baselines::Mat4 out;
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                out[r * 4 + c] = static_cast<double>(_m(r, c));
        return out;
    }

    class COrbSlam3Adapter : public cyc_baselines::IAdapter
    {
    public:
        const char* name() const override { return "ORB-SLAM3"; }

        bool init(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, std::string& _out_error) override;
        bool uses_imu() const override { return m_bInertial; }
        bool uses_depth() const override { return m_bDepth; }
        bool wants_gray() const override { return true; }
        bool track(const cyc_baselines::Frame& _frame, const std::vector<cyc_baselines::ImuSample>& _imu, cyc_baselines::Output& _out) override;
        bool map_points(std::vector<double>& _out_xyz_Wa) override;
        void shutdown() override;

    private:
        bool write_settings(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, const std::string& _path) const;
        void save_final_trajectory();

    private:
        ORB_SLAM3::System*          m_pSlam = nullptr;
        ORB_SLAM3::System::eSensor  m_Sensor = ORB_SLAM3::System::IMU_RGBD;
        bool                        m_bInertial = true;
        bool                        m_bDepth = true;

        cyc_baselines::Mat4         m_T_C_B = cyc_baselines::mat4_identity();   // CyC body in the camera frame
        cyc_baselines::Mat4         m_T_I_B = cyc_baselines::mat4_identity();   // CyC body in the IMU frame

        int                         m_Epoch = 0;
        ORB_SLAM3::Map*             m_pEpochMap = nullptr;  // the map m_Epoch was taken from (owned by the Atlas)
        bool                        m_bGravityAligned = false;
        long long                   m_NumOk = 0;
        double                      m_TimeOrigin = 0.;      // t_abs - t of the frames
        std::string                 m_WorkDir;
        std::string                 m_FinalTrajectoryPath;
    };

    bool COrbSlam3Adapter::write_settings(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, const std::string& _path) const
    {
        // Key -> value, in the order they are written. The tuning values are those of ORB-SLAM3's own RealSense
        // D435i RGB-D-inertial example (Examples/RGB-D-Inertial/RealSense_D435i.yaml).
        std::vector<std::pair<std::string, std::string> > entries;
        const auto add = [&entries](const std::string& _key, const std::string& _value) { entries.emplace_back(_key, _value); };

        add("File.version", "\"1.0\"");
        add("Camera.type", "\"PinHole\"");
        add("Camera1.fx", yaml_real(_calib.fx));
        add("Camera1.fy", yaml_real(_calib.fy));
        add("Camera1.cx", yaml_real(_calib.cx));
        add("Camera1.cy", yaml_real(_calib.cy));

        // Without distortion coefficients ORB-SLAM3 treats the camera as an ideal pinhole
        const bool bDistortion = _calib.dist[0] != 0. || _calib.dist[1] != 0. || _calib.dist[2] != 0. || _calib.dist[3] != 0. || _calib.dist[4] != 0.;
        if (bDistortion)
        {
            add("Camera1.k1", yaml_real(_calib.dist[0]));
            add("Camera1.k2", yaml_real(_calib.dist[1]));
            add("Camera1.p1", yaml_real(_calib.dist[2]));
            add("Camera1.p2", yaml_real(_calib.dist[3]));
            if (_calib.dist[4] != 0.)
                add("Camera1.k3", yaml_real(_calib.dist[4]));
        }

        add("Camera.width", std::to_string(_calib.width));
        add("Camera.height", std::to_string(_calib.height));
        add("Camera.fps", std::to_string(static_cast<int>(_calib.fps + 0.5)));
        add("Camera.RGB", "0");     // the images are handed over as gray

        // Depth: metres (factor 1), close/far threshold of 40 baselines as in the example
        add("Stereo.ThDepth", "40.0");
        add("Stereo.b", yaml_real(_calib.baseline));
        add("RGBD.DepthMapFactor", "1.0");

        if (_calib.has_imu)
        {
            add("IMU.NoiseGyro", yaml_real(_calib.gyro_noise));
            add("IMU.NoiseAcc", yaml_real(_calib.acc_noise));
            add("IMU.GyroWalk", yaml_real(_calib.gyro_walk));
            add("IMU.AccWalk", yaml_real(_calib.acc_walk));
            add("IMU.Frequency", yaml_real(_calib.imu_rate));
            add("IMU.InsertKFsWhenLost", "0");
        }

        add("ORBextractor.nFeatures", "1250");
        add("ORBextractor.scaleFactor", "1.2");
        add("ORBextractor.nLevels", "8");
        add("ORBextractor.iniThFAST", "20");
        add("ORBextractor.minThFAST", "7");

        // Read by ORB-SLAM3 even when no viewer is created
        add("Viewer.KeyFrameSize", "0.05");
        add("Viewer.KeyFrameLineWidth", "1.0");
        add("Viewer.GraphLineWidth", "0.9");
        add("Viewer.PointSize", "2.0");
        add("Viewer.CameraSize", "0.08");
        add("Viewer.CameraLineWidth", "3.0");
        add("Viewer.ViewpointX", "0.0");
        add("Viewer.ViewpointY", "-0.7");
        add("Viewer.ViewpointZ", "-3.5");
        add("Viewer.ViewpointF", "500.0");

        // orb.<Key> parameters of the filter replace or add keys
        const cyc_baselines::Params overrides = cyc_baselines::params_with_prefix(_params, "orb.");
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
        f << "# Generated by Filter_Vision_OrbSlam3 from the CyC calibration. Rewritten at every start.\n\n";
        for (size_t i = 0; i < entries.size(); ++i)
            f << entries[i].first << ": " << entries[i].second << "\n";

        if (_calib.has_imu)
        {
            // Camera pose in the IMU ("body" for ORB-SLAM3) frame: p_I = T_b_c1 * p_C
            const cyc_baselines::Mat4 T_I_C = cyc_baselines::mat4_mul(cyc_baselines::mat4_inv(_calib.T_B_I), _calib.T_B_C);
            f << "\nIMU.T_b_c1: !!opencv-matrix\n   rows: 4\n   cols: 4\n   dt: f\n   data: [";
            for (int i = 0; i < 16; ++i)
                f << std::setprecision(10) << T_I_C[i] << (i < 15 ? ", " : "");
            f << "]\n";
        }

        return f.good();
    }

    bool COrbSlam3Adapter::init(const cyc_baselines::Calibration& _calib, const cyc_baselines::Params& _params, std::string& _out_error)
    {
        // ---- Modality
        const std::string slam_type = cyc_baselines::param(_params, "slam_type", _calib.has_imu ? "rgbd_imu" : "rgbd");
        if (slam_type == "rgbd_imu")        m_Sensor = ORB_SLAM3::System::IMU_RGBD;
        else if (slam_type == "rgbd")       m_Sensor = ORB_SLAM3::System::RGBD;
        else if (slam_type == "mono_imu")   m_Sensor = ORB_SLAM3::System::IMU_MONOCULAR;
        else if (slam_type == "mono")       m_Sensor = ORB_SLAM3::System::MONOCULAR;
        else
        {
            _out_error = "unknown slam_type '" + slam_type + "' (rgbd_imu, rgbd, mono_imu, mono)";
            return false;
        }
        m_bInertial = (m_Sensor == ORB_SLAM3::System::IMU_RGBD || m_Sensor == ORB_SLAM3::System::IMU_MONOCULAR);
        m_bDepth    = (m_Sensor == ORB_SLAM3::System::IMU_RGBD || m_Sensor == ORB_SLAM3::System::RGBD);

        if (m_bInertial && !_calib.has_imu)
        {
            _out_error = "slam_type '" + slam_type + "' needs an IMU";
            return false;
        }
        if (m_bDepth && !_calib.has_depth)
        {
            _out_error = "slam_type '" + slam_type + "' needs a depth image";
            return false;
        }

        m_T_C_B = cyc_baselines::mat4_inv(_calib.T_B_C);
        m_T_I_B = cyc_baselines::mat4_inv(_calib.T_B_I);
        m_WorkDir = _calib.work_dir;
        m_FinalTrajectoryPath = cyc_baselines::param(_params, "final_trajectory");

        // ---- Vocabulary and settings. Checked here: ORB-SLAM3 calls exit() on a file it cannot open.
        const std::string vocabulary = cyc_baselines::param(_params, "vocab", ORBSLAM3_DEFAULT_VOCABULARY);
        if (!file_exists(vocabulary))
        {
            _out_error = "ORB vocabulary '" + vocabulary + "' not found (text format, ORBvoc.txt). Set the 'vocab' parameter.";
            return false;
        }

        std::string settings = cyc_baselines::param(_params, "settings");
        if (settings.empty())
        {
            settings = m_WorkDir + "/orbslam3.yaml";
            if (!write_settings(_calib, _params, settings))
            {
                _out_error = "cannot write the settings file '" + settings + "'";
                return false;
            }
        }
        else if (!file_exists(settings))
        {
            _out_error = "settings file '" + settings + "' not found";
            return false;
        }

        std::cout << "ORB-SLAM3 adapter: mode " << slam_type << ", settings " << settings << ", vocabulary " << vocabulary << std::endl;

        // No viewer: the Pangolin viewer is not part of this build (see headless/ViewerStubs.cpp)
        m_pSlam = new ORB_SLAM3::System(vocabulary, settings, m_Sensor, false);
        return true;
    }

    bool COrbSlam3Adapter::track(const cyc_baselines::Frame& _frame, const std::vector<cyc_baselines::ImuSample>& _imu, cyc_baselines::Output& _out)
    {
        if (m_pSlam == nullptr)
            return false;

        m_TimeOrigin = _frame.t_abs - _frame.t;

        // The IMU measurements since the previous frame, as ORB-SLAM3's examples pass them
        std::vector<ORB_SLAM3::IMU::Point> imu_points;
        if (m_bInertial)
        {
            imu_points.reserve(_imu.size());
            for (size_t i = 0; i < _imu.size(); ++i)
                imu_points.emplace_back(
                    static_cast<float>(_imu[i].acc[0]), static_cast<float>(_imu[i].acc[1]), static_cast<float>(_imu[i].acc[2]),
                    static_cast<float>(_imu[i].gyro[0]), static_cast<float>(_imu[i].gyro[1]), static_cast<float>(_imu[i].gyro[2]),
                    _imu[i].t);
        }

        Sophus::SE3f Tcw;
        if (m_bDepth)
            Tcw = m_pSlam->TrackRGBD(_frame.image, _frame.depth, _frame.t, imu_points);
        else
            Tcw = m_pSlam->TrackMonocular(_frame.image, _frame.t, imu_points);

        // ---- Tracking state (ORB-SLAM3's values are those of CyC, plus -1 "not ready" and 5 "OK, KLT")
        const int state = m_pSlam->GetTrackingState();
        switch (state)
        {
            case 0:  _out.state = cyc_baselines::TRACKING_NO_IMAGES; break;
            case 2:
            case 5:  _out.state = cyc_baselines::TRACKING_OK; break;
            case 3:  _out.state = cyc_baselines::TRACKING_RECENTLY_LOST; break;
            case 4:  _out.state = cyc_baselines::TRACKING_LOST; break;
            default: _out.state = cyc_baselines::TRACKING_NOT_INITIALIZED; break;
        }

        // While RECENTLY_LOST an inertial ORB-SLAM3 keeps predicting the pose from the IMU: published as such, the
        // tracking state tells it apart (the CyC SLAM publishes its RECENTLY_LOST poses the same way)
        const bool bOk = (_out.state == cyc_baselines::TRACKING_OK);
        _out.pose_valid = bOk || (m_bInertial && _out.state == cyc_baselines::TRACKING_RECENTLY_LOST && m_NumOk > 0);
        if (!_out.pose_valid)
            return true;

        // ---- World frame of the pose. ORB-SLAM3 redefines it when it starts a new map and when the IMU
        // initialization (and its two refinements) rotates the map onto gravity. The map of the tracked points says
        // which frame this pose is in: map id and inertial stage make the epoch. A map merge brings back the id of
        // the older map, which CBaselineFilter recognizes.
        if (bOk)
        {
            ++m_NumOk;

            const std::vector<ORB_SLAM3::MapPoint*> map_points = m_pSlam->GetTrackedMapPoints();
            ORB_SLAM3::Map* pMap = nullptr;
            int num_matches = 0;
            for (size_t i = 0; i < map_points.size(); ++i)
            {
                if (map_points[i] == nullptr)
                    continue;
                ++num_matches;
                if (pMap == nullptr && !map_points[i]->isBad())
                    pMap = map_points[i]->GetMap();
            }
            _out.num_map_matches = num_matches;

            if (pMap != nullptr)
            {
                int stage = 0;
                if (m_bInertial && pMap->isImuInitialized())
                    stage = pMap->GetIniertialBA2() ? 3 : (pMap->GetIniertialBA1() ? 2 : 1);

                m_Epoch = static_cast<int>(pMap->GetId()) * 4 + stage;
                m_pEpochMap = pMap;
                m_bGravityAligned = (stage > 0);

                _out.num_map_points = static_cast<int>(pMap->MapPointsInMap());
                _out.num_keyframes  = static_cast<int>(pMap->KeyFramesInMap());
            }
        }
        _out.world_epoch = m_Epoch;
        _out.gravity_aligned = m_bGravityAligned;

        // ---- Body pose: T_Wa_B = T_Wa_C * T_C_B, with T_Wa_C the inverse of the returned camera-from-world pose
        const Eigen::Matrix4f T_Wa_C = Tcw.inverse().matrix();
        _out.T_Wa_B = cyc_baselines::mat4_mul(to_mat4(T_Wa_C), m_T_C_B);

        return true;
    }

    // The points of the map the published pose is expressed in (as ORB-SLAM3's own MapDrawer reads them)
    bool COrbSlam3Adapter::map_points(std::vector<double>& _out_xyz_Wa)
    {
        if (m_pEpochMap == nullptr)
            return false;

        const std::vector<ORB_SLAM3::MapPoint*> points = m_pEpochMap->GetAllMapPoints();
        _out_xyz_Wa.reserve(3 * points.size());
        for (ORB_SLAM3::MapPoint* pMP : points)
        {
            if (pMP == nullptr || pMP->isBad())
                continue;
            const Eigen::Vector3f p = pMP->GetWorldPos();
            _out_xyz_Wa.insert(_out_xyz_Wa.end(), { static_cast<double>(p.x()), static_cast<double>(p.y()), static_cast<double>(p.z()) });
        }
        return !_out_xyz_Wa.empty();
    }

    // ORB-SLAM3's trajectory after its last optimization, rewritten as TUM lines with Unix times and CyC body poses.
    // SaveTrajectoryEuRoC() gives, per tracked frame, "t[ns] x y z qx qy qz qw" of the IMU (inertial modes) or of the
    // camera, relative to the first keyframe of the largest map.
    void COrbSlam3Adapter::save_final_trajectory()
    {
        const std::string raw_path = m_WorkDir + "/orbslam3_final_raw.txt";
        if (m_Sensor == ORB_SLAM3::System::MONOCULAR)
            m_pSlam->SaveKeyFrameTrajectoryEuRoC(raw_path);     // frame trajectory is not available for monocular
        else
            m_pSlam->SaveTrajectoryEuRoC(raw_path);

        std::ifstream in(raw_path.c_str());
        std::ofstream out(m_FinalTrajectoryPath.c_str(), std::ios::out | std::ios::trunc);
        if (!in.is_open() || !out.is_open())
        {
            std::cerr << "ORB-SLAM3 adapter: cannot write the final trajectory '" << m_FinalTrajectoryPath << "'" << std::endl;
            return;
        }

        const cyc_baselines::Mat4& T_X_B = m_bInertial ? m_T_I_B : m_T_C_B;

        double t_ns, x, y, z, qx, qy, qz, qw;
        while (in >> t_ns >> x >> y >> z >> qx >> qy >> qz >> qw)
        {
            Eigen::Matrix4d T_ref_X = Eigen::Matrix4d::Identity();
            T_ref_X.block<3, 3>(0, 0) = Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
            T_ref_X.block<3, 1>(0, 3) = Eigen::Vector3d(x, y, z);

            cyc_baselines::Mat4 m;
            for (int r = 0; r < 4; ++r)
                for (int c = 0; c < 4; ++c)
                    m[r * 4 + c] = T_ref_X(r, c);
            const cyc_baselines::Mat4 T_ref_B = cyc_baselines::mat4_mul(m, T_X_B);

            Eigen::Matrix3d R;
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    R(r, c) = T_ref_B[r * 4 + c];
            const Eigen::Quaterniond q(R);

            out << std::fixed << std::setprecision(6) << (t_ns * 1e-9 + m_TimeOrigin) << " "
                << std::setprecision(9) << T_ref_B[3] << " " << T_ref_B[7] << " " << T_ref_B[11] << " "
                << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << "\n";
        }
    }

    void COrbSlam3Adapter::shutdown()
    {
        if (m_pSlam == nullptr)
            return;

        m_pSlam->Shutdown();

        // Shutdown() only asks the local mapping and loop closing threads to finish
        std::this_thread::sleep_for(std::chrono::milliseconds(500));

        if (!m_FinalTrajectoryPath.empty() && m_NumOk > 10)
            save_final_trajectory();

        // ORB-SLAM3's System has no destructor and does not join its threads: like its own examples, the object is
        // left to the end of the process.
        m_pSlam = nullptr;
    }
}

namespace cyc_baselines
{
    IAdapter* create_adapter()
    {
        return new COrbSlam3Adapter();
    }
}

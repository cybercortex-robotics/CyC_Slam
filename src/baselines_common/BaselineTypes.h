// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Types exchanged between the CyC side of a baseline filter (CBaselineFilter) and the side that talks to the
// competing algorithm (an IAdapter implementation).
//
// The two sides are separate translation units on purpose: the adapter never includes a CyC header and the
// filter never includes a header of the competing algorithm. Nothing but the C++ standard library and cv::Mat
// crosses between them, so the macros of CyC_TYPES.h (PI, GRAVITY, ...), the `using namespace std` of the
// algorithms' headers and their Eigen build flags cannot interfere with each other.
//
// This header must stay C++14 clean: some adapters are compiled with the standard their algorithm expects.

#ifndef CYC_BASELINE_TYPES_H_
#define CYC_BASELINE_TYPES_H_

#include <array>
#include <map>
#include <string>
#include <vector>
#include <opencv2/core.hpp>

namespace cyc_baselines
{
    // Rigid transform, row-major 4x4. A plain array: no Eigen type crosses the adapter interface.
    typedef std::array<double, 16> Mat4;

    inline Mat4 mat4_identity()
    {
        Mat4 m;
        m.fill(0.);
        m[0] = m[5] = m[10] = m[15] = 1.;
        return m;
    }

    inline Mat4 mat4_mul(const Mat4& _a, const Mat4& _b)
    {
        Mat4 m;
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
            {
                double s = 0.;
                for (int k = 0; k < 4; ++k)
                    s += _a[r * 4 + k] * _b[k * 4 + c];
                m[r * 4 + c] = s;
            }
        return m;
    }

    // Inverse of a rigid transform: [R t; 0 1]^-1 = [R^T -R^T t; 0 1]
    inline Mat4 mat4_inv(const Mat4& _a)
    {
        Mat4 m = mat4_identity();
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                m[r * 4 + c] = _a[c * 4 + r];
        for (int r = 0; r < 3; ++r)
            m[r * 4 + 3] = -(m[r * 4 + 0] * _a[3] + m[r * 4 + 1] * _a[7] + m[r * 4 + 2] * _a[11]);
        return m;
    }

    // Everything an algorithm needs to know about the sensors. Filled once by CBaselineFilter from the CyC sensor
    // models, so every competing algorithm runs on exactly the calibration the CyC SLAM filter uses.
    //
    // Frames: B = CyC body (x front, y left, z up), C = camera optical frame (x right, y down, z front), I = IMU.
    // T_B_C maps a point given in C into B (CBaseSensorModel::extrinsics() of the camera), T_B_I likewise for the IMU.
    struct Calibration
    {
        // Camera
        int     width = 0;
        int     height = 0;
        double  fps = 30.;
        double  fx = 0., fy = 0., cx = 0., cy = 0.;
        double  dist[5] = { 0., 0., 0., 0., 0. };   // k1, k2, p1, p2, k3 (OpenCV order)
        bool    has_depth = false;
        double  depth_min = 0.1;                    // [m]
        double  depth_max = 10.;                    // [m]
        double  baseline = 0.05;                    // [m], stereo baseline of the depth sensor (> 0)
        Mat4    T_B_C = mat4_identity();

        // IMU. The noise values are passed on as they stand in the CyC .cal file (see CBaselineFilter.cpp)
        bool    has_imu = false;
        double  imu_rate = 200.;                    // [Hz]
        double  acc_noise = 0.;
        double  gyro_noise = 0.;
        double  acc_walk = 0.;
        double  gyro_walk = 0.;
        double  gravity = 9.81;                     // [m/s^2]
        Mat4    T_B_I = mat4_identity();

        // Folder the adapter may write its generated configuration files into (exists, ends without a separator)
        std::string work_dir;
    };

    struct ImuSample
    {
        double t = 0.;                  // [s]
        double acc[3] = { 0., 0., 0. }; // [m/s^2], IMU frame
        double gyro[3] = { 0., 0., 0. };// [rad/s], IMU frame
    };

    struct Frame
    {
        double      t = 0.;     // [s], on the IMU clock (the camera-IMU offset of the filter is already applied). Counted
                                // from shortly before the first sample, so it is small: see t_abs for the real time
        double      t_abs = 0.; // [s], the same instant as a Unix time: what trajectory files must carry
        long long   id = 0;     // running index of the frames handed to the adapter
        cv::Mat     image;      // CV_8UC1 when the adapter asked for gray, otherwise as the camera delivers it (BGR8 or gray)
        cv::Mat     depth;      // CV_32FC1 in metres, registered to the image; empty when there is none. 0 = no measurement
    };

    // Same values as CyC_TRACKING_STATE (and as ORB-SLAM's tracking states)
    enum TrackingState
    {
        TRACKING_NO_IMAGES = 0,
        TRACKING_NOT_INITIALIZED = 1,
        TRACKING_OK = 2,
        TRACKING_RECENTLY_LOST = 3,
        TRACKING_LOST = 4
    };

    struct Output
    {
        // True when the algorithm produced no estimate for this frame by design (a front end that passes on only
        // every n-th frame to its estimator): the filter then publishes nothing for it.
        bool            skipped = false;

        // Pose of the CyC body in the world frame of the algorithm (Wa). Valid only when pose_valid is true.
        bool            pose_valid = false;
        Mat4            T_Wa_B = mat4_identity();

        // True when z of Wa is known to point up (an inertial estimator after its initialization)
        bool            gravity_aligned = false;

        // Identifies the world frame Wa this pose is expressed in. The adapter changes it whenever the algorithm
        // redefines Wa (a new map, the IMU initialization of ORB-SLAM3, a re-initialization after a failure). The
        // filter then re-anchors the published trajectory, so a redefinition of the frame does not show up as a jump
        // of the robot. A value used before means the algorithm is back in that earlier frame (a map merge): the
        // filter restores the anchor it had.
        int             world_epoch = 0;

        TrackingState   state = TRACKING_NOT_INITIALIZED;

        bool            has_velocity = false;
        double          vel_Wa[3] = { 0., 0., 0. };     // body velocity in Wa [m/s]

        bool            has_bias = false;
        double          bias_acc[3] = { 0., 0., 0. };
        double          bias_gyro[3] = { 0., 0., 0. };

        int             num_map_points = -1;
        int             num_map_matches = -1;
        int             num_keyframes = -1;
    };

    // The custom parameters of the filter, as written in the datablock configuration file
    typedef std::map<std::string, std::string> Params;

    inline std::string param(const Params& _params, const std::string& _name, const std::string& _default = std::string())
    {
        const Params::const_iterator it = _params.find(_name);
        return (it == _params.end() || it->second.empty()) ? _default : it->second;
    }

    inline double param_double(const Params& _params, const std::string& _name, const double _default)
    {
        const std::string s = param(_params, _name);
        if (s.empty())
            return _default;
        try { return std::stod(s); }
        catch (...) { return _default; }
    }

    inline int param_int(const Params& _params, const std::string& _name, const int _default)
    {
        const std::string s = param(_params, _name);
        if (s.empty())
            return _default;
        try { return std::stoi(s); }
        catch (...) { return _default; }
    }

    inline bool param_bool(const Params& _params, const std::string& _name, const bool _default)
    {
        const std::string s = param(_params, _name);
        if (s.empty())
            return _default;
        return s == "1" || s == "true" || s == "True" || s == "TRUE" || s == "on" || s == "yes";
    }

    // The parameters whose name starts with _prefix, with the prefix removed: {name = "orb.ORBextractor.nFeatures", ...}
    // with the prefix "orb." gives the native key "ORBextractor.nFeatures" of the algorithm.
    inline Params params_with_prefix(const Params& _params, const std::string& _prefix)
    {
        Params out;
        for (Params::const_iterator it = _params.begin(); it != _params.end(); ++it)
            if (it->first.size() > _prefix.size() && it->first.compare(0, _prefix.size(), _prefix) == 0)
                out[it->first.substr(_prefix.size())] = it->second;
        return out;
    }
}

#endif // CYC_BASELINE_TYPES_H_

// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Interface between CBaselineFilter and one competing algorithm. Each Filter_Vision_* baseline implements it in
// its own adapter translation unit and returns an instance from cyc_baselines::create_adapter().
//
// C++14 clean, see BaselineTypes.h.

#ifndef CYC_IBASELINE_ADAPTER_H_
#define CYC_IBASELINE_ADAPTER_H_

#include "BaselineTypes.h"

namespace cyc_baselines
{
    class IAdapter
    {
    public:
        virtual ~IAdapter() {}

        // Short name, used for the log lines and for the work folder
        virtual const char* name() const = 0;

        // Creates the algorithm. Called once, from the filter's enable(). The modality (with or without IMU, with
        // or without depth) is chosen here from _params and _calib; the three queries below are valid afterwards.
        virtual bool init(const Calibration& _calib, const Params& _params, std::string& _out_error) = 0;

        virtual bool uses_imu() const = 0;      // the filter then delivers the IMU samples with the frames
        virtual bool uses_depth() const = 0;    // the filter then converts the depth image to CV_32FC1 metres
        virtual bool wants_gray() const = 0;    // the filter then converts the image to CV_8UC1

        // How far past a frame's timestamp the IMU data must reach before the frame is handed over [s]. Estimators
        // that propagate to (image time + estimated camera-IMU offset) need a sample beyond that instant.
        virtual double imu_lookahead() const { return 0.; }

        // One camera frame. _imu holds the samples not delivered yet with t <= _frame.t + imu_lookahead(), in time
        // order (empty when uses_imu() is false). Returns false only on a failure the filter should report; a frame
        // on which the algorithm has no pose yet returns true with _out.pose_valid == false.
        virtual bool track(const Frame& _frame, const std::vector<ImuSample>& _imu, Output& _out) = 0;

        // The landmarks of the algorithm, for display only: x0 y0 z0 x1 y1 z1 ... in the Wa of the last pose track()
        // returned (its world_epoch). Called by the filter right after a track() that gave a valid pose, outside the
        // timed section and at most every few hundred ms, so copying a large map here does not show in the timings.
        // Returns false when the algorithm has no map to show (the default).
        virtual bool map_points(std::vector<double>& _out_xyz_Wa) { (void)_out_xyz_Wa; return false; }

        // Stops the algorithm's threads and writes what it was asked to write. Called once, from disable().
        virtual void shutdown() = 0;
    };

    // Defined once per baseline filter, in its adapter translation unit
    IAdapter* create_adapter();
}

#endif // CYC_IBASELINE_ADAPTER_H_

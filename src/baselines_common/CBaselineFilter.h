// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// CyC filter shared by all the baseline (competing algorithm) filters. It reads the camera and IMU filters,
// synchronizes them, hands them to the algorithm through cyc_baselines::IAdapter and publishes the result as a
// CycStateNavigation (CyC_NAV), the output type of Filter_Vision_GraphSense. The algorithm itself lives behind the
// adapter, in a translation unit that includes no CyC header.
//
// Each Filter_Vision_<Algorithm> library is this class + its adapter + the two exported functions of a CyC filter.

#ifndef CBaselineFilter_H_
#define CBaselineFilter_H_

#include "CCycFilterBase.h"
#include "IBaselineAdapter.h"
#include <Eigen/StdVector>
#include <atomic>
#include <deque>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <thread>

class CBaselineFilter : public CCycFilterBase
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    CBaselineFilter(CycDatablockKey _key, const std::string& _filter_type);
    CBaselineFilter(const ConfigFilterParameters& _params, const std::string& _filter_type);
    ~CBaselineFilter() override;

    bool enable() override;
    bool disable() override;

private:
    struct PendingFrame
    {
        cyc_baselines::Frame    frame;
        CyC_TIME_UNIT           timestamp_ms = -1;  // capture time on the IMU clock (image timestamp + camera-IMU offset)
    };

    bool process() override;
    void loadFromDatastream(const std::string& _datastream_entry, const std::string& _db_root_path) override;

    void imu_thread();
    void read_image();
    void drain_imu();
    void track(const PendingFrame& _pending, const std::vector<cyc_baselines::ImuSample>& _imu);
    void publish(const PendingFrame& _pending, const cyc_baselines::Output& _out, const bool _ok, const double _track_ms);

    double          to_seconds(const CyC_TIME_UNIT _timestamp_ms);
    Eigen::Matrix4d predict_published(const double _t) const;

private:
    std::unique_ptr<cyc_baselines::IAdapter> m_pAdapter;
    bool            m_bUseImu = false;
    bool            m_bUseDepth = false;
    bool            m_bWantsGray = true;

    // Inputs
    CCycFilterBase* m_pInputFilterImage = nullptr;
    CCycFilterBase* m_pInputFilterImu = nullptr;
    CyC_TIME_UNIT   m_LastReadTsImage = -1;     // filter timestamp of the last image read
    CyC_TIME_UNIT   m_LastImageTimestamp = -1;  // capture timestamp of the last image accepted
    CyC_TIME_UNIT   m_LastImuTimestamp = -1;    // timestamp of the last IMU sample accepted
    double          m_TimeOffsetMs = 0.;        // camera-IMU offset: capture time = image timestamp + offset
    CyC_TIME_UNIT   m_TimeOriginMs = -1;        // subtracted from every timestamp handed to the algorithm
    bool            m_bClockMismatch = false;

    // IMU samples: collected by imu_thread(), validated and queued by drain_imu()
    std::thread             m_ImuThread;
    std::atomic<bool>       m_bImuThreadRun{ false };
    std::mutex              m_ImuMutex;
    CycImus                 m_ImuCache;
    CyC_TIME_UNIT           m_LastReadTsImu = -1;
    std::deque<cyc_baselines::ImuSample> m_ImuBuffer;

    // Frames waiting for the IMU to reach their timestamp
    std::deque<PendingFrame> m_Pending;
    long long                m_FrameCounter = 0;

    // Published trajectory: Body_W = m_T_W_Wa * T_Wa_B
    Eigen::Matrix4d m_InitPose_Body_W = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d m_T_W_Wa = Eigen::Matrix4d::Identity();
    bool            m_bAnchored = false;
    int             m_WorldEpoch = 0;
    std::map<int, Eigen::Matrix4d, std::less<int>, Eigen::aligned_allocator<std::pair<const int, Eigen::Matrix4d>>> m_Anchors;  // world epoch -> its W <- Wa
    Eigen::Matrix4d m_Published[2] = { Eigen::Matrix4d::Identity(), Eigen::Matrix4d::Identity() };   // [0] latest, [1] the one before
    double          m_PublishedTime[2] = { -1., -1. };

    CycStateNavigation m_Nav;

    // Map points for display: m_Nav.map_points_W, rebuilt from the adapter's map at most every MAP_SNAPSHOT_PERIOD_MS
    bool                m_bPublishMapPoints = false;  // parameter publish_map_points
    std::vector<double> m_MapPointsWa;          // reused buffer for IAdapter::map_points()
    int                 m_MapSnapshotEpoch = -1;  // world epoch the current snapshot was taken in
    void            update_map_snapshot(const CyC_TIME_UNIT _timestamp_ms);

    // Output files (optional)
    std::ofstream   m_TrajectoryFile;
    std::ofstream   m_TimingFile;

    // Statistics
    long long       m_NumTracked = 0;
    long long       m_NumValid = 0;
    long long       m_NumDroppedFrames = 0;
    long long       m_NumDroppedImu = 0;
    double          m_SumTrackMs = 0.;
    double          m_MaxTrackMs = 0.;
    bool            m_bWarnedDepth = false;
    bool            m_bWarnedSize = false;
    int             m_ImageWidth = 0;
    int             m_ImageHeight = 0;
};

#endif // CBaselineFilter_H_

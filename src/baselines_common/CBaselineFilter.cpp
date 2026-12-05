// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#include "CBaselineFilter.h"
#include "BaselineLog.h"
#include "sensors/CPinholeCameraSensorModel.h"
#include "sensors/CImuSensorModel.h"
#include "os/CFileUtils.h"
#include "os/CyC_FILESYSTEM.h"
#include <opencv2/imgproc.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>

namespace
{
    // Frames waiting for IMU data. Past this the oldest is dropped: an algorithm slower than the camera, or an
    // IMU that stopped, must not make the filter fall further and further behind.
    constexpr size_t        MAX_PENDING_FRAMES = 3;
    constexpr size_t        MAX_IMU_BUFFER = 20000;

    // Same sanity limits as CTracker::update(imu): full scale of MEMS IMUs. Recorder garbage (acc_z = 8e10,
    // ts = 0) would otherwise be integrated by every algorithm.
    constexpr float         MAX_IMU_ACC_MS2 = 160.f;
    constexpr float         MAX_IMU_GYRO_RADS = 35.f;

    // Camera and IMU timestamps further apart than this are on different clocks
    constexpr CyC_TIME_UNIT CLOCK_MISMATCH_MS = 60000;

    // The time handed to the algorithms starts this long before the first sample, so that it is small (no loss
    // of precision where an algorithm stores time in a float) and never negative
    constexpr CyC_TIME_UNIT TIME_ORIGIN_MARGIN_MS = 10000;

    // The published pose is extrapolated over at most this long when the algorithm redefines its world frame
    constexpr double        MAX_PREDICT_GAP_S = 1.0;
    constexpr double        MAX_VELOCITY_DT_S = 0.5;

    constexpr long long     STATS_EVERY_N_FRAMES = 200;

    // The map points published for display are rebuilt at most this often (as the CyC SLAM's map snapshot)
    constexpr CyC_TIME_UNIT MAP_SNAPSHOT_PERIOD_MS = 500;

    cyc_baselines::Mat4 to_mat4(const Eigen::Matrix4f& _m)
    {
        cyc_baselines::Mat4 out;
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                out[r * 4 + c] = static_cast<double>(_m(r, c));
        return out;
    }

    Eigen::Matrix4d to_eigen(const cyc_baselines::Mat4& _m)
    {
        Eigen::Matrix4d out;
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                out(r, c) = _m[r * 4 + c];
        return out;
    }

    Eigen::Matrix4d inverse_rigid(const Eigen::Matrix4d& _T)
    {
        Eigen::Matrix4d out = Eigen::Matrix4d::Identity();
        out.block<3, 3>(0, 0) = _T.block<3, 3>(0, 0).transpose();
        out.block<3, 1>(0, 3) = -out.block<3, 3>(0, 0) * _T.block<3, 1>(0, 3);
        return out;
    }

    // Yaw of R = Rz(yaw) * Ry(pitch) * Rx(roll)
    double yaw_of(const Eigen::Matrix4d& _T)
    {
        return std::atan2(_T(1, 0), _T(0, 0));
    }

    // W <- Wa that puts _T_Wa_B exactly on _target (all 6 DoF). For a world frame with no known vertical.
    Eigen::Matrix4d anchor_6dof(const Eigen::Matrix4d& _target_W_B, const Eigen::Matrix4d& _T_Wa_B)
    {
        return _target_W_B * inverse_rigid(_T_Wa_B);
    }

    // W <- Wa as a yaw and a translation only: the position and the heading of _T_Wa_B land on _target, while its
    // roll and pitch are kept. For a gravity-aligned Wa: z stays up in W.
    Eigen::Matrix4d anchor_4dof(const Eigen::Matrix4d& _target_W_B, const Eigen::Matrix4d& _T_Wa_B)
    {
        const double yaw = yaw_of(_target_W_B) - yaw_of(_T_Wa_B);
        Eigen::Matrix4d out = Eigen::Matrix4d::Identity();
        out.block<3, 3>(0, 0) = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        out.block<3, 1>(0, 3) = _target_W_B.block<3, 1>(0, 3) - out.block<3, 3>(0, 0) * _T_Wa_B.block<3, 1>(0, 3);
        return out;
    }

    std::string resolve_path(const std::string& _base, const std::string& _path)
    {
        const fs::path p(_path);
        return p.is_absolute() ? p.string() : (fs::path(_base) / p).string();
    }
}

// The way into the CyC log for the adapters and their algorithms (see BaselineLog.h)
void cyc_baselines::log_line(const cyc_baselines::LogLevel _level, const std::string& _line)
{
    switch (_level)
    {
        case cyc_baselines::LogLevel::Error:
            spdlog::error("{}", _line);
            break;
        case cyc_baselines::LogLevel::Warn:
            spdlog::warn("{}", _line);
            break;
        default:
            spdlog::info("{}", _line);
            break;
    }
}

CBaselineFilter::CBaselineFilter(CycDatablockKey _key, const std::string& _filter_type) :
    CCycFilterBase(_key)
{
    setFilterType(_filter_type);
    m_OutputDataType = CyC_NAV;
}

CBaselineFilter::CBaselineFilter(const ConfigFilterParameters& _params, const std::string& _filter_type) :
    CCycFilterBase(_params)
{
    setFilterType(_filter_type);
    m_OutputDataType = CyC_NAV;
}

CBaselineFilter::~CBaselineFilter()
{
    disable();
}

bool CBaselineFilter::enable()
{
    // ---------------------------------------------------------------- Inputs
    for (const auto& src : getInputSources())
    {
        if (src.pCycFilter == nullptr)
            continue;

        switch (src.pCycFilter->getOutputDataType())
        {
            case CyC_IMAGE:
                m_pInputFilterImage = src.pCycFilter;
                break;
            case CyC_IMU:
                m_pInputFilterImu = src.pCycFilter;
                break;
            default:
                log_warn("input filter {} is neither a camera nor an IMU: ignored.", src.pCycFilter->getFilterKey().nFilterID);
                break;
        }
    }

    if (m_pInputFilterImage == nullptr)
    {
        log_error("no camera filter given as input.");
        m_bIsEnabled = false;
        return false;
    }

    const CPinholeCameraSensorModel* pCam = dynamic_cast<CPinholeCameraSensorModel*>(m_pInputFilterImage->getSensorModel());
    if (pCam == nullptr)
    {
        log_error("the camera filter carries no pinhole calibration.");
        m_bIsEnabled = false;
        return false;
    }

    // As Filter_Vision_GraphSense: the filter exposes the camera model, without owning it
    this->m_pSensorModel = std::shared_ptr<CBaseSensorModel>(m_pInputFilterImage->getSensorModel(), [](CBaseSensorModel*) {});

    const CImuSensorModel* pImu = (m_pInputFilterImu != nullptr) ? dynamic_cast<CImuSensorModel*>(m_pInputFilterImu->getSensorModel()) : nullptr;

    // ---------------------------------------------------------------- Parameters
    cyc_baselines::Params params;
    for (const auto& p : m_CustomParameters)
        params[p.first] = p.second;

    m_pAdapter.reset(cyc_baselines::create_adapter());
    if (m_pAdapter == nullptr)
    {
        log_error("the algorithm adapter could not be created.");
        m_bIsEnabled = false;
        return false;
    }

    // Initial body pose "x, y, z, roll, pitch, yaw" [m, rad], as for Filter_Vision_GraphSense
    CPose init_pose;
    if (!cyc_baselines::param(params, "initial_pose").empty())
        init_pose.update(cyc_baselines::param(params, "initial_pose"));
    m_InitPose_Body_W = init_pose.transform().cast<double>();
    m_Nav.Body_W = init_pose;

    // Camera-IMU time offset [ms]: capture time on the IMU clock = image timestamp + offset. The CyC SLAM filter
    // estimates it online (CCamImuTimeOffset); give its converged value here to run the algorithms on the same
    // timing. OpenVINS and VINS-RGBD refine it themselves, ORB-SLAM3 and RTAB-Map take it as it is.
    m_TimeOffsetMs = cyc_baselines::param_double(params, "time_offset_ms", 0.);

    // Map points in the published CycStateNavigation (map_points_W), for Octoviz. Off by default: with several
    // filters in one view the clouds hide each other.
    m_bPublishMapPoints = cyc_baselines::param_bool(params, "publish_map_points", false);

    // ---------------------------------------------------------------- Calibration
    cyc_baselines::Calibration calib;
    calib.width  = pCam->width();
    calib.height = pCam->height();
    calib.fx = pCam->fx_px();
    calib.fy = pCam->fy_px();
    calib.cx = pCam->cx();
    calib.cy = pCam->cy();
    calib.dist[0] = pCam->D_k1();
    calib.dist[1] = pCam->D_k2();
    calib.dist[2] = pCam->D_p1();
    calib.dist[3] = pCam->D_p2();
    calib.dist[4] = pCam->D_k3();
    calib.has_depth = cyc_baselines::param_bool(params, "has_depth", true);
    calib.depth_min = pCam->min_range();
    calib.depth_max = pCam->max_range();
    calib.baseline  = (std::abs(pCam->b()) > 1e-4f) ? std::abs(pCam->b()) : 0.05;
    calib.T_B_C     = to_mat4(pCam->extrinsics().transform());

    // Frame rate: the camera filter's sampling time, unless given
    const CyC_TIME_UNIT cam_dt_ms = m_pInputFilterImage->getDt();
    calib.fps = cyc_baselines::param_double(params, "fps", cam_dt_ms > 0 ? 1000. / static_cast<double>(cam_dt_ms) : 30.);

    if (pImu != nullptr)
    {
        // The four values are handed over as they stand in the .cal file. They enter the CyC SLAM as the noise of
        // a VINS-Mono style preintegration; ORB-SLAM3 and OpenVINS read the same numbers as continuous-time
        // densities (their native meaning in a Kalibr file). Override per algorithm with its own parameters
        // (orb.IMU.NoiseAcc, ov.imu.accelerometer_noise_density, vins.acc_n, ...) if a different scaling is wanted.
        calib.has_imu    = true;
        calib.imu_rate   = cyc_baselines::param_double(params, "imu_rate", 200.);
        calib.acc_noise  = pImu->getNoiseAcc();
        calib.gyro_noise = pImu->getNoiseGyro();
        calib.acc_walk   = pImu->getRandwalkAcc();
        calib.gyro_walk  = pImu->getRandwalkGyro();
        calib.gravity    = GRAVITY;
        calib.T_B_I      = to_mat4(pImu->extrinsics().transform());
    }

    // Work folder for the configuration files the adapter generates
    calib.work_dir = resolve_path(getGlobalBasePath(), cyc_baselines::param(params, "work_dir", "logs/eval/" + getFilterName()));
    try
    {
        fs::create_directories(fs::path(calib.work_dir));
    }
    catch (const std::exception& e)
    {
        log_error("cannot create the work folder '{}': {}", calib.work_dir, e.what());
        m_bIsEnabled = false;
        return false;
    }

    // Paths given relative to the base path of the core are made absolute for the adapter
    for (const char* key : { "settings", "config", "vocab", "database", "final_trajectory" })
    {
        const std::string value = cyc_baselines::param(params, key);
        if (!value.empty())
            params[key] = resolve_path(getGlobalBasePath(), value);
    }

    // ---------------------------------------------------------------- Algorithm
    std::string error;
    if (!m_pAdapter->init(calib, params, error))
    {
        log_error("{} could not be initialized: {}", m_pAdapter->name(), error);
        m_pAdapter.reset();
        m_bIsEnabled = false;
        return false;
    }

    m_bUseImu    = m_pAdapter->uses_imu();
    m_bUseDepth  = m_pAdapter->uses_depth();
    m_bWantsGray = m_pAdapter->wants_gray();
    m_ImageWidth  = calib.width;
    m_ImageHeight = calib.height;

    if (m_bUseImu && (m_pInputFilterImu == nullptr || pImu == nullptr))
    {
        log_error("{} runs in an inertial mode, but no IMU filter with a calibration is given as input.", m_pAdapter->name());
        m_pAdapter->shutdown();
        m_pAdapter.reset();
        m_bIsEnabled = false;
        return false;
    }

    // ---------------------------------------------------------------- Output files
    // trajectory: TUM format (timestamp[s] tx ty tz qx qy qz qw), one line per frame with a valid pose, as published
    // timing:     timestamp_ms, tracking time of the algorithm [ms], tracking state, pose valid
    const std::string trajectory_path = cyc_baselines::param(params, "trajectory");
    if (!trajectory_path.empty())
    {
        m_TrajectoryFile.open(resolve_path(getGlobalBasePath(), trajectory_path), std::ios::out | std::ios::trunc);
        if (!m_TrajectoryFile.is_open())
            log_warn("cannot open the trajectory file '{}'.", trajectory_path);
    }

    const std::string timing_path = cyc_baselines::param(params, "timing");
    if (!timing_path.empty())
    {
        m_TimingFile.open(resolve_path(getGlobalBasePath(), timing_path), std::ios::out | std::ios::trunc);
        if (m_TimingFile.is_open())
            m_TimingFile << "timestamp_ms,track_ms,tracking_state,pose_valid" << std::endl;
        else
            log_warn("cannot open the timing file '{}'.", timing_path);
    }

    // ---------------------------------------------------------------- IMU thread
    if (m_bUseImu)
    {
        m_bImuThreadRun = true;
        m_ImuThread = std::thread(&CBaselineFilter::imu_thread, this);
    }

    log_info("{} enabled ({}x{} @ {:.1f} fps, imu = {}, depth = {}, time offset = {:.1f} ms)", m_pAdapter->name(),
        calib.width, calib.height, calib.fps, m_bUseImu, m_bUseDepth, m_TimeOffsetMs);

    m_bIsEnabled = true;
    return true;
}

bool CBaselineFilter::disable()
{
    if (isRunning())
        stop();

    m_bImuThreadRun = false;
    if (m_ImuThread.joinable())
        m_ImuThread.join();

    if (m_pAdapter != nullptr)
    {
        if (m_NumTracked > 0)
            log_info("{}: {} frames tracked, {} with a pose, {} dropped; tracking time mean {:.1f} ms, max {:.1f} ms", m_pAdapter->name(),
                m_NumTracked, m_NumValid, m_NumDroppedFrames, m_SumTrackMs / static_cast<double>(m_NumTracked), m_MaxTrackMs);

        m_pAdapter->shutdown();
        m_pAdapter.reset();
    }

    if (m_TrajectoryFile.is_open())
        m_TrajectoryFile.close();
    if (m_TimingFile.is_open())
        m_TimingFile.close();

    m_bIsEnabled = false;
    return true;
}

void CBaselineFilter::loadFromDatastream(const std::string& _datastream_entry, const std::string& _db_root_path)
{
    // The baselines are never replayed from a recording: they are run on the replayed camera and IMU
}

// Collects every IMU batch the IMU filter publishes. A thread of its own, as in Filter_Vision_GraphSense: the
// batches keep coming while process() is busy with a frame.
void CBaselineFilter::imu_thread()
{
    while (m_bImuThreadRun)
    {
        const CyC_TIME_UNIT ts = m_pInputFilterImu->getTimestampStop();
        if (ts > m_LastReadTsImu)
        {
            m_LastReadTsImu = ts;

            CycImus batch;
            if (m_pInputFilterImu->getData(batch))
            {
                std::lock_guard<std::mutex> lock(m_ImuMutex);
                m_ImuCache.insert(m_ImuCache.end(), batch.begin(), batch.end());
            }
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
}

double CBaselineFilter::to_seconds(const CyC_TIME_UNIT _timestamp_ms)
{
    if (m_TimeOriginMs < 0)
        m_TimeOriginMs = _timestamp_ms - TIME_ORIGIN_MARGIN_MS;

    return static_cast<double>(_timestamp_ms - m_TimeOriginMs) * 1e-3;
}

// Moves the samples collected by the IMU thread into the queue the frames are served from. Corrupt, duplicated and
// out-of-order samples are dropped here, once, for every algorithm alike.
void CBaselineFilter::drain_imu()
{
    CycImus cache;
    {
        std::lock_guard<std::mutex> lock(m_ImuMutex);
        cache.swap(m_ImuCache);
    }

    for (const CycImu& imu : cache)
    {
        if (imu.timestamp <= 0 || !imu.acc.allFinite() || !imu.gyro.allFinite() ||
            imu.acc.norm() > MAX_IMU_ACC_MS2 || imu.gyro.norm() > MAX_IMU_GYRO_RADS)
        {
            ++m_NumDroppedImu;
            continue;
        }

        if (imu.timestamp <= m_LastImuTimestamp)
            continue;
        m_LastImuTimestamp = imu.timestamp;

        cyc_baselines::ImuSample sample;
        sample.t = to_seconds(imu.timestamp);
        if (sample.t < 0.)
            continue;
        for (int i = 0; i < 3; ++i)
        {
            sample.acc[i]  = static_cast<double>(imu.acc[i]);
            sample.gyro[i] = static_cast<double>(imu.gyro[i]);
        }
        m_ImuBuffer.push_back(sample);
    }

    while (m_ImuBuffer.size() > MAX_IMU_BUFFER)
        m_ImuBuffer.pop_front();
}

// Reads the newest image of the camera filter, converts it to what the adapter asked for and queues it
void CBaselineFilter::read_image()
{
    const CyC_TIME_UNIT ts = m_pInputFilterImage->getTimestampStop();
    if (ts <= m_LastReadTsImage)
        return;

    CycImages images;
    if (!m_pInputFilterImage->getData(images) || images.empty())
        return;
    m_LastReadTsImage = ts;

    const CycImage_& img = images.front();
    if (img.empty1() || img.nTimestamp <= m_LastImageTimestamp)
        return;     // no image, or one already seen
    m_LastImageTimestamp = img.nTimestamp;

    if (!m_bWarnedSize && (static_cast<int>(img.nCols) != m_ImageWidth || static_cast<int>(img.nRows) != m_ImageHeight))
    {
        m_bWarnedSize = true;
        log_warn("the images are {}x{} but the calibration is for {}x{}.", img.nCols, img.nRows, m_ImageWidth, m_ImageHeight);
    }

    PendingFrame pending;
    pending.timestamp_ms = img.nTimestamp + static_cast<CyC_TIME_UNIT>(std::llround(m_TimeOffsetMs));
    pending.frame.t = to_seconds(pending.timestamp_ms);
    pending.frame.t_abs = static_cast<double>(pending.timestamp_ms) * 1e-3;
    if (pending.frame.t < 0.)
        return;

    // Image. The camera filter delivers BGR8 (color stream, cv::imread) or 8-bit gray (infrared stream)
    const cv::Mat src(static_cast<int>(img.nRows), static_cast<int>(img.nCols), static_cast<int>(img.nType1), img.pData1);
    if (m_bWantsGray && src.channels() == 3)
        cv::cvtColor(src, pending.frame.image, cv::COLOR_BGR2GRAY);
    else if (m_bWantsGray && src.channels() == 4)
        cv::cvtColor(src, pending.frame.image, cv::COLOR_BGRA2GRAY);
    else
        pending.frame.image = src.clone();

    // Depth: 16-bit millimetres (current recordings and driver) or float metres (older recordings)
    if (m_bUseDepth)
    {
        if (img.empty2())
        {
            if (!m_bWarnedDepth)
            {
                m_bWarnedDepth = true;
                log_error("the algorithm needs depth, but the camera filter delivers none. Frames are skipped.");
            }
            return;
        }

        const cv::Mat depth(static_cast<int>(img.nRows), static_cast<int>(img.nCols), static_cast<int>(img.nType2), img.pData2);
        if (depth.type() == CV_16UC1)
            depth.convertTo(pending.frame.depth, CV_32FC1, 0.001);
        else if (depth.type() == CV_32FC1)
            pending.frame.depth = depth.clone();
        else
        {
            if (!m_bWarnedDepth)
            {
                m_bWarnedDepth = true;
                log_error("unsupported depth image type {} (expected 16-bit millimetres or float metres). Frames are skipped.", depth.type());
            }
            return;
        }
        cv::patchNaNs(pending.frame.depth, 0.);
    }

    pending.frame.id = m_FrameCounter++;
    m_Pending.push_back(std::move(pending));

    while (m_Pending.size() > MAX_PENDING_FRAMES)
    {
        m_Pending.pop_front();
        ++m_NumDroppedFrames;
    }
}

bool CBaselineFilter::process()
{
    if (m_pAdapter == nullptr)
        return false;

    read_image();
    if (m_bUseImu)
        drain_imu();

    // Camera and IMU on different clocks (e.g. icdt_l6_01): an inertial algorithm cannot run
    if (m_bUseImu && !m_bClockMismatch && m_LastImageTimestamp > 0 && m_LastImuTimestamp > 0 &&
        std::llabs(m_LastImageTimestamp - m_LastImuTimestamp) > CLOCK_MISMATCH_MS)
    {
        m_bClockMismatch = true;
        log_error("camera timestamp {} and IMU timestamp {} are on different clocks. Nothing is tracked.", m_LastImageTimestamp, m_LastImuTimestamp);
    }
    if (m_bClockMismatch)
    {
        m_Pending.clear();
        return false;
    }

    bool bPublished = false;
    while (!m_Pending.empty())
    {
        const PendingFrame& pending = m_Pending.front();

        std::vector<cyc_baselines::ImuSample> imu;
        if (m_bUseImu)
        {
            // The frame is handed over once the IMU data covers it
            const double t_needed = pending.frame.t + m_pAdapter->imu_lookahead();
            if (m_ImuBuffer.empty() || m_ImuBuffer.back().t < t_needed)
                break;

            while (!m_ImuBuffer.empty() && m_ImuBuffer.front().t <= t_needed)
            {
                imu.push_back(m_ImuBuffer.front());
                m_ImuBuffer.pop_front();
            }
        }

        track(pending, imu);
        m_Pending.pop_front();
        bPublished = true;
    }

    return bPublished;
}

void CBaselineFilter::track(const PendingFrame& _pending, const std::vector<cyc_baselines::ImuSample>& _imu)
{
    cyc_baselines::Output out;

    const auto t_start = std::chrono::steady_clock::now();
    const bool ok = m_pAdapter->track(_pending.frame, _imu, out);
    const double track_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();

    ++m_NumTracked;
    m_SumTrackMs += track_ms;
    m_MaxTrackMs = std::max(m_MaxTrackMs, track_ms);

    // A frame the algorithm's front end kept to itself: its time counts, there is nothing to publish
    if (ok && out.skipped)
    {
        if (m_TimingFile.is_open())
            m_TimingFile << _pending.timestamp_ms << "," << std::fixed << std::setprecision(3) << track_ms << ",-1,0" << std::endl;
        return;
    }

    publish(_pending, out, ok, track_ms);

    if (m_NumTracked % STATS_EVERY_N_FRAMES == 0)
        log_info("{}: {} frames, {} with a pose, {} dropped, {} corrupt IMU samples; tracking time mean {:.1f} ms, max {:.1f} ms", m_pAdapter->name(),
            m_NumTracked, m_NumValid, m_NumDroppedFrames, m_NumDroppedImu, m_SumTrackMs / static_cast<double>(m_NumTracked), m_MaxTrackMs);
}

// Where the published body would be at time _t, from the last two published poses (constant velocity). Used as the
// target when the algorithm redefines its world frame, so that the published trajectory continues where it was.
Eigen::Matrix4d CBaselineFilter::predict_published(const double _t) const
{
    const double dt_last = m_PublishedTime[0] - m_PublishedTime[1];
    const double dt_pred = _t - m_PublishedTime[0];

    // No usable pair, or too long ago (the algorithm was lost): the last published pose is held
    if (m_PublishedTime[1] < 0. || dt_last <= 0. || dt_last > MAX_VELOCITY_DT_S || dt_pred <= 0. || dt_pred > MAX_PREDICT_GAP_S)
        return m_Published[0];

    const double alpha = dt_pred / dt_last;
    const Eigen::Matrix3d R1 = m_Published[1].block<3, 3>(0, 0);
    const Eigen::Matrix3d R0 = m_Published[0].block<3, 3>(0, 0);
    const Eigen::AngleAxisd dR(R1.transpose() * R0);

    Eigen::Matrix4d out = Eigen::Matrix4d::Identity();
    out.block<3, 3>(0, 0) = R0 * Eigen::AngleAxisd(alpha * dR.angle(), dR.axis()).toRotationMatrix();
    out.block<3, 1>(0, 3) = m_Published[0].block<3, 1>(0, 3) + alpha * (m_Published[0].block<3, 1>(0, 3) - m_Published[1].block<3, 1>(0, 3));
    return out;
}

// The algorithm's landmarks in W, for display (Octoviz draws CycStateNavigation::map_points_W). Rebuilt every
// MAP_SNAPSHOT_PERIOD_MS, and at once when the algorithm redefines its world frame. A new shared snapshot each time:
// readers holding the previous one keep it intact.
void CBaselineFilter::update_map_snapshot(const CyC_TIME_UNIT _timestamp_ms)
{
    if (!m_bPublishMapPoints)
        return;

    const std::shared_ptr<const CycVoxels>& prev = m_Nav.map_points_W;
    if (prev != nullptr && m_MapSnapshotEpoch == m_WorldEpoch && _timestamp_ms - prev->timestamp < MAP_SNAPSHOT_PERIOD_MS)
        return;

    m_MapPointsWa.clear();
    if (!m_pAdapter->map_points(m_MapPointsWa))
        return;

    auto snap = std::make_shared<CycVoxels>(prev != nullptr ? prev->id + 1 : 0, _timestamp_ms);    // id: version
    snap->reserve(m_MapPointsWa.size() / 3);
    const Eigen::Matrix3d R = m_T_W_Wa.block<3, 3>(0, 0);
    const Eigen::Vector3d t = m_T_W_Wa.block<3, 1>(0, 3);
    for (size_t i = 0; i + 2 < m_MapPointsWa.size(); i += 3)
    {
        const Eigen::Vector3d p_W = R * Eigen::Vector3d(m_MapPointsWa[i], m_MapPointsWa[i + 1], m_MapPointsWa[i + 2]) + t;
        if (p_W.allFinite())
            snap->emplace_back(static_cast<float>(p_W.x()), static_cast<float>(p_W.y()), static_cast<float>(p_W.z()), 1.f, static_cast<CyC_INT>(i / 3));
    }

    m_Nav.map_points_W = std::move(snap);
    m_MapSnapshotEpoch = m_WorldEpoch;
}

void CBaselineFilter::publish(const PendingFrame& _pending, const cyc_baselines::Output& _out, const bool _ok, const double _track_ms)
{
    const bool bValid = _ok && _out.pose_valid;

    m_Nav.timestamp       = _pending.timestamp_ms;
    m_Nav.tracking_state  = _ok ? static_cast<CyC_TRACKING_STATE>(_out.state) : CyC_TRACKING_LOST;
    m_Nav.num_map_points  = _out.num_map_points;
    m_Nav.num_map_matches = _out.num_map_matches;
    m_Nav.num_keyframes   = _out.num_keyframes;
    m_Nav.is_keyframe     = false;

    if (bValid)
    {
        const Eigen::Matrix4d T_Wa_B = to_eigen(_out.T_Wa_B);

        // The algorithm's world frame Wa is tied to the published W on the first pose, and again whenever the
        // algorithm redefines Wa (new map, IMU initialization, re-initialization). The published body then continues
        // from where it was instead of jumping with the frame. A Wa with a known vertical is tied by yaw and
        // translation only, so that z of W becomes (and stays) up.
        if (!m_bAnchored || _out.world_epoch != m_WorldEpoch)
        {
            const Eigen::Matrix4d target = m_bAnchored ? predict_published(_pending.frame.t) : m_InitPose_Body_W;

            // A world frame the algorithm had before (ORB-SLAM3 merging its active map into an older one) comes back
            // with the anchor it had: the body then moves to where that map says it is, which is a correction of the
            // drift in between and not a redefinition. A new world frame is tied to the predicted pose.
            const auto known = m_Anchors.find(_out.world_epoch);
            if (known != m_Anchors.end())
            {
                m_T_W_Wa = known->second;
            }
            else
            {
                m_T_W_Wa = _out.gravity_aligned ? anchor_4dof(target, T_Wa_B) : anchor_6dof(target, T_Wa_B);
                m_Anchors[_out.world_epoch] = m_T_W_Wa;
            }

            if (m_bAnchored)
            {
                // What is left: the attitude correction of a 4-DoF anchor, or the jump onto a known map. Reported as
                // a reset, as the CyC SLAM does when its W moves.
                const Eigen::Matrix4d delta = (m_T_W_Wa * T_Wa_B) * inverse_rigid(target);
                const double angle = Eigen::AngleAxisd(Eigen::Matrix3d(delta.block<3, 3>(0, 0))).angle();
                if (delta.block<3, 1>(0, 3).norm() > 1e-3 || std::abs(angle) > 0.1 * DEG2RAD)
                {
                    m_Nav.reset_delta_W = CPose(Eigen::Matrix4f(delta.cast<float>()));
                    ++m_Nav.reset_counter;
                }
                log_info("{}: world frame redefined by the algorithm (epoch {} -> {}), trajectory re-anchored.", m_pAdapter->name(), m_WorldEpoch, _out.world_epoch);
            }

            m_bAnchored = true;
            m_WorldEpoch = _out.world_epoch;

            // The previous poses belong to the old anchor: no velocity across the change
            m_PublishedTime[0] = m_PublishedTime[1] = -1.;
        }

        const Eigen::Matrix4d Body_W = m_T_W_Wa * T_Wa_B;

        // Velocity: the algorithm's own if it has one, else the difference of the last two published positions
        Eigen::Vector3d velocity_W = Eigen::Vector3d::Zero();
        if (_out.has_velocity)
        {
            velocity_W = m_T_W_Wa.block<3, 3>(0, 0) * Eigen::Vector3d(_out.vel_Wa[0], _out.vel_Wa[1], _out.vel_Wa[2]);
        }
        else if (m_PublishedTime[0] >= 0.)
        {
            const double dt = _pending.frame.t - m_PublishedTime[0];
            if (dt > 0. && dt <= MAX_VELOCITY_DT_S)
                velocity_W = (Body_W.block<3, 1>(0, 3) - m_Published[0].block<3, 1>(0, 3)) / dt;
        }

        m_Published[1] = m_Published[0];
        m_PublishedTime[1] = m_PublishedTime[0];
        m_Published[0] = Body_W;
        m_PublishedTime[0] = _pending.frame.t;

        m_Nav.Body_W = CPose(Eigen::Matrix4f(Body_W.cast<float>()));
        m_Nav.Velocity_W = velocity_W.cast<float>();
        if (_out.has_bias)
        {
            m_Nav.Bias_Acc_I  = Eigen::Vector3f(static_cast<float>(_out.bias_acc[0]), static_cast<float>(_out.bias_acc[1]), static_cast<float>(_out.bias_acc[2]));
            m_Nav.Bias_Gyro_I = Eigen::Vector3f(static_cast<float>(_out.bias_gyro[0]), static_cast<float>(_out.bias_gyro[1]), static_cast<float>(_out.bias_gyro[2]));
        }
        ++m_NumValid;

        // After the pose: the points are tied to W with the anchor this frame used (outside the timed track())
        update_map_snapshot(_pending.timestamp_ms);

        if (m_TrajectoryFile.is_open())
        {
            const Eigen::Quaterniond q(Eigen::Matrix3d(Body_W.block<3, 3>(0, 0)));
            m_TrajectoryFile << std::fixed << std::setprecision(6) << static_cast<double>(_pending.timestamp_ms) * 1e-3 << " "
                << std::setprecision(9) << Body_W(0, 3) << " " << Body_W(1, 3) << " " << Body_W(2, 3) << " "
                << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;    // flushed: the app exits without disable()
        }
    }
    else
    {
        // No pose on this frame: the last published pose is held, at rest (as the CyC SLAM does while LOST)
        m_Nav.Velocity_W.setZero();
    }

    if (m_TimingFile.is_open())
        m_TimingFile << _pending.timestamp_ms << "," << std::fixed << std::setprecision(3) << _track_ms << ","
            << static_cast<int>(m_Nav.tracking_state) << "," << (bValid ? 1 : 0) << std::endl;

    updateData(m_Nav);
}

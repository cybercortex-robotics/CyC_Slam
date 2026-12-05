// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Empty implementations of ORB-SLAM3's Viewer and MapDrawer, compiled in place of its Viewer.cc and MapDrawer.cc.
//
// The two classes only draw (Pangolin / OpenGL). The rest of ORB-SLAM3 refers to them in four places: System
// creates a MapDrawer and, when asked for a viewer, a Viewer; Tracking hands the current camera pose to the
// MapDrawer and pauses the Viewer around a reset. The adapter never asks for a viewer, so no Viewer object exists
// and its functions here are only there for the linker. Nothing of the estimation is touched.
//
// The class declarations are ORB-SLAM3's own (Viewer.h, MapDrawer.h), compiled against headless/pangolin/pangolin.h.

#include "Viewer.h"
#include "MapDrawer.h"

namespace ORB_SLAM3
{

// ------------------------------------------------------------------------------------------------------ MapDrawer
MapDrawer::MapDrawer(Atlas* pAtlas, const string& strSettingPath, Settings* settings) :
    mpAtlas(pAtlas),
    mKeyFrameSize(0.05f),
    mKeyFrameLineWidth(1.f),
    mGraphLineWidth(0.9f),
    mPointSize(2.f),
    mCameraSize(0.08f),
    mCameraLineWidth(3.f)
{
}

void MapDrawer::newParameterLoader(Settings* settings)
{
}

void MapDrawer::DrawMapPoints()
{
}

void MapDrawer::DrawKeyFrames(const bool bDrawKF, const bool bDrawGraph, const bool bDrawInertialGraph, const bool bDrawOptLba)
{
}

void MapDrawer::DrawCurrentCamera(pangolin::OpenGlMatrix& Twc)
{
}

void MapDrawer::SetCurrentCameraPose(const Sophus::SE3f& Tcw)
{
    unique_lock<mutex> lock(mMutexCamera);
    mCameraPose = Tcw.inverse();
}

void MapDrawer::SetReferenceKeyFrame(KeyFrame* pKF)
{
}

void MapDrawer::GetCurrentOpenGLCameraMatrix(pangolin::OpenGlMatrix& M, pangolin::OpenGlMatrix& MOw)
{
}

bool MapDrawer::ParseViewerParamFile(cv::FileStorage& fSettings)
{
    return true;
}

// --------------------------------------------------------------------------------------------------------- Viewer
Viewer::Viewer(System* pSystem, FrameDrawer* pFrameDrawer, MapDrawer* pMapDrawer, Tracking* pTracking, const string& strSettingPath, Settings* settings) :
    both(false),
    mpSystem(pSystem),
    mpFrameDrawer(pFrameDrawer),
    mpMapDrawer(pMapDrawer),
    mpTracker(pTracking),
    mT(33.),
    mImageWidth(0.f),
    mImageHeight(0.f),
    mImageViewerScale(1.f),
    mViewpointX(0.f),
    mViewpointY(0.f),
    mViewpointZ(0.f),
    mViewpointF(0.f),
    mbFinishRequested(false),
    mbFinished(true),
    mbStopped(true),
    mbStopRequested(false),
    mbStopTrack(false)
{
}

void Viewer::newParameterLoader(Settings* settings)
{
}

// Nothing to draw: the thread function returns at once
void Viewer::Run()
{
    SetFinish();
}

void Viewer::RequestFinish()
{
    unique_lock<mutex> lock(mMutexFinish);
    mbFinishRequested = true;
}

// Tracking waits for isStopped() after RequestStop(): a viewer that draws nothing is always stopped
void Viewer::RequestStop()
{
    unique_lock<mutex> lock(mMutexStop);
    mbStopped = true;
}

bool Viewer::isFinished()
{
    unique_lock<mutex> lock(mMutexFinish);
    return mbFinished;
}

bool Viewer::isStopped()
{
    unique_lock<mutex> lock(mMutexStop);
    return mbStopped;
}

bool Viewer::isStepByStep()
{
    return false;
}

void Viewer::Release()
{
}

bool Viewer::ParseViewerParamFile(cv::FileStorage& fSettings)
{
    return true;
}

bool Viewer::Stop()
{
    return false;
}

bool Viewer::CheckFinish()
{
    unique_lock<mutex> lock(mMutexFinish);
    return mbFinishRequested;
}

void Viewer::SetFinish()
{
    unique_lock<mutex> lock(mMutexFinish);
    mbFinished = true;
}

} // namespace ORB_SLAM3

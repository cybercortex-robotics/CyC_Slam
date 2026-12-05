// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Stand-in for <pangolin/pangolin.h>, so that ORB-SLAM3 builds without Pangolin and OpenGL (headless boards).
//
// ORB-SLAM3 includes Pangolin from Map.h, MapDrawer.h, System.cc and its viewer. Outside the two viewer sources
// (Viewer.cc and MapDrawer.cc, which are not compiled: see ViewerStubs.cpp) it only needs the two types below to
// exist: the thumbnail pointer of Map and the matrix arguments of MapDrawer's declarations.

#ifndef CYC_ORBSLAM3_HEADLESS_PANGOLIN_H_
#define CYC_ORBSLAM3_HEADLESS_PANGOLIN_H_

typedef unsigned char GLubyte;

namespace pangolin
{
    struct OpenGlMatrix
    {
        double m[16];
    };
}

#endif // CYC_ORBSLAM3_HEADLESS_PANGOLIN_H_

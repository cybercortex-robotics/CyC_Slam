# Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
# Author: Sorin Mihai Grigorescu
#
# Baseline filter: RTAB-Map (Labbe and Michaud, Journal of Field Robotics 2019), https://github.com/introlab/rtabmap
# Modes: RGB-D with IMU (default with an IMU: gravity from the IMU), RGB-D. Visual odometry (frame to map, local
# bundle adjustment) plus the graph SLAM back end with loop closure.
#
# RTAB-Map is BSD licensed. It is built here without its optional GPL parts (Madgwick filter) and without Qt.
#
# Unlike the other baselines, RTAB-Map is built by its own CMake project (it generates sources and has a long list
# of optional dependencies): configured, built and installed into the build tree the first time this file is
# processed, which takes several minutes, then found as a package.
#
# System packages needed (Debian / Ubuntu): libpcl-dev libsqlite3-dev zlib1g-dev
# Recommended: g2o (and/or GTSAM) development packages. RTAB-Map uses g2o for the local bundle adjustment of its
# odometry and for graph optimization; without it, it falls back to odometry without bundle adjustment and to
# TORO, which is a weaker baseline than what its authors ship. The adapter logs which optimizers it found.

set(FILTER_NAME Filter_Vision_RtabMap)

include(${CMAKE_CURRENT_SOURCE_DIR}/../baselines_common/cmake/CycBaselines.cmake)
cyc_baselines_begin()

# ---------------------------------------------------------------------------------------------------------- Source
cyc_baselines_fetch(RTABMAP
    https://github.com/introlab/rtabmap.git
    0.24.2
    8cd2f81a735722402d1e220147c4e83a1a746eaf)

# ----------------------------------------------------------------------------------------------------------- Build
# Against the OpenCV that CycCore is linked with: cv::Mat objects pass between the two inside one process
cyc_baselines_opencv_dir(CYC_RTABMAP_OPENCV_DIR)

set(RTABMAP_INSTALL_DIR "${CMAKE_BINARY_DIR}/_baselines/rtabmap/install")

cyc_baselines_build_external(rtabmap "${RTABMAP_SOURCE_DIR}" "${RTABMAP_INSTALL_DIR}"
    -DOpenCV_DIR=${CYC_RTABMAP_OPENCV_DIR}
    -DBUILD_SHARED_LIBS=ON
    -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON
    # Library only
    -DBUILD_APP=OFF
    -DBUILD_TOOLS=OFF
    -DBUILD_EXAMPLES=OFF
    -DBUILD_TESTING=OFF
    -DBUILD_PERF_TESTS=OFF
    -DWITH_QT=OFF
    -DWITH_PYTHON=OFF
    -DWITH_TORCH=OFF
    # No GPL parts
    -DWITH_MADGWICK=OFF
    # No sensor drivers: the data comes from the CyC camera and IMU filters
    -DWITH_FREENECT=OFF
    -DWITH_FREENECT2=OFF
    -DWITH_K4W2=OFF
    -DWITH_K4A=OFF
    -DWITH_OPENNI=OFF
    -DWITH_OPENNI2=OFF
    -DWITH_DC1394=OFF
    -DWITH_FLYCAPTURE2=OFF
    -DWITH_ZED=OFF
    -DWITH_ZEDOC=OFF
    -DWITH_REALSENSE=OFF
    -DWITH_REALSENSE_SLAM=OFF
    -DWITH_REALSENSE2=OFF
    -DWITH_MYNTEYE=OFF
    -DWITH_DEPTHAI=OFF
    # Not needed for RGB-D odometry and loop closure
    -DWITH_PDAL=OFF
    -DWITH_LIBLAS=OFF
    -DWITH_OCTOMAP=OFF
    -DWITH_MRPT=OFF
    -DWITH_POINTMATCHER=OFF
    -DWITH_FASTCV=OFF
    -DWITH_OPENGV=OFF
    -DWITH_APRILTAG=OFF
    # g2o, GTSAM and TORO are left on: used when installed (see the note at the top)
    )

# RTABMapConfig.cmake looks for the OpenCV it was built with
set(OpenCV_DIR "${CYC_RTABMAP_OPENCV_DIR}")
find_package(RTABMap REQUIRED PATHS "${RTABMAP_INSTALL_DIR}" NO_DEFAULT_PATH)
message(STATUS "Baselines: RTAB-Map ${RTABMap_VERSION} from ${RTABMap_DIR}")

# ---------------------------------------------------------------------------------------------------------- Filter
cyc_baselines_add_filter(${FILTER_NAME}
    FILTER_SOURCE           src/CRtabMapFilter.cpp
    ADAPTER_SOURCES         src/CRtabMapAdapter.cpp
    ADAPTER_LIBS            rtabmap::core
    ADAPTER_CXX_STANDARD    17)

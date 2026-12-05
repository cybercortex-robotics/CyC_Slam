# Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
# Author: Sorin Mihai Grigorescu
#
# Baseline filter: OpenVINS (Geneva et al., ICRA 2020), https://github.com/rpng/open_vins
# Mode: monocular-inertial MSCKF (the camera image and the IMU; the depth image is not used).
#
# OpenVINS is GPLv3: this filter is for evaluation only and must not be distributed with the CyC libraries.
#
# System packages needed (Debian / Ubuntu): libboost-system-dev libboost-filesystem-dev libboost-thread-dev
# libboost-date-time-dev, and Ceres as for Filter_Vision_GraphSense.

set(FILTER_NAME Filter_Vision_OpenVins)

include(${CMAKE_CURRENT_SOURCE_DIR}/../baselines_common/cmake/CycBaselines.cmake)
cyc_baselines_begin()

# ---------------------------------------------------------------------------------------------------------- Source
cyc_baselines_fetch(OPENVINS
    https://github.com/rpng/open_vins.git
    v2.7
    93adc241390d13e99232652cf05cbe18a93c7bea)

set(OV ${OPENVINS_SOURCE_DIR})

find_package(Boost REQUIRED COMPONENTS system filesystem thread date_time)

# ------------------------------------------------------------------------------------------------------- Algorithm
# The ROS-free build of ov_msckf (ov_msckf/cmake/ROS1.cmake): its own sources plus those of ov_core and ov_init,
# with the same files left out. Upstream locates them through CMAKE_SOURCE_DIR, which only works when ov_msckf is
# the top project, so the lists are rebuilt here.
file(GLOB_RECURSE OV_CORE_SOURCES "${OV}/ov_core/src/*.cpp")
list(FILTER OV_CORE_SOURCES EXCLUDE REGEX ".*test_profile\\.cpp$")
list(FILTER OV_CORE_SOURCES EXCLUDE REGEX ".*test_webcam\\.cpp$")
list(FILTER OV_CORE_SOURCES EXCLUDE REGEX ".*test_tracking\\.cpp$")

file(GLOB_RECURSE OV_INIT_SOURCES "${OV}/ov_init/src/*.cpp")
list(FILTER OV_INIT_SOURCES EXCLUDE REGEX ".*test_dynamic_init\\.cpp$")
list(FILTER OV_INIT_SOURCES EXCLUDE REGEX ".*test_dynamic_mle\\.cpp$")
list(FILTER OV_INIT_SOURCES EXCLUDE REGEX ".*test_simulation\\.cpp$")
list(FILTER OV_INIT_SOURCES EXCLUDE REGEX ".*Simulator\\.cpp$")

set(OV_MSCKF_SOURCES
    ${OV}/ov_msckf/src/dummy.cpp
    ${OV}/ov_msckf/src/sim/Simulator.cpp
    ${OV}/ov_msckf/src/state/State.cpp
    ${OV}/ov_msckf/src/state/StateHelper.cpp
    ${OV}/ov_msckf/src/state/Propagator.cpp
    ${OV}/ov_msckf/src/core/VioManager.cpp
    ${OV}/ov_msckf/src/core/VioManagerHelper.cpp
    ${OV}/ov_msckf/src/update/UpdaterHelper.cpp
    ${OV}/ov_msckf/src/update/UpdaterMSCKF.cpp
    ${OV}/ov_msckf/src/update/UpdaterSLAM.cpp
    ${OV}/ov_msckf/src/update/UpdaterZeroVelocity.cpp)

# C++14, as upstream requires
cyc_baselines_algorithm_library(openvins_core
    CXX_STANDARD 14
    SOURCES ${OV_CORE_SOURCES} ${OV_INIT_SOURCES} ${OV_MSCKF_SOURCES}
    INCLUDES
        ${OV}/ov_core/src
        ${OV}/ov_init/src
        ${OV}/ov_msckf/src)

# No ROS; no ArUco tags (they need the OpenCV contrib module, and are not used on these datasets)
target_compile_definitions(openvins_core PUBLIC ROS_AVAILABLE=0 ENABLE_ARUCO_TAGS=0)
cyc_baselines_eigen(openvins_core)
cyc_baselines_opencv(openvins_core)
cyc_baselines_ceres(openvins_core)
target_link_libraries(openvins_core PUBLIC Boost::system Boost::filesystem Boost::thread Boost::date_time pthread)

# ---------------------------------------------------------------------------------------------------------- Filter
cyc_baselines_add_filter(${FILTER_NAME}
    FILTER_SOURCE           src/COpenVinsFilter.cpp
    ADAPTER_SOURCES         src/COpenVinsAdapter.cpp
    ADAPTER_LIBS            openvins_core
    ADAPTER_DEFINITIONS     OPENVINS_DEFAULT_CONFIG="${OV}/config/rs_d455/estimator_config.yaml"
    ADAPTER_CXX_STANDARD    14)

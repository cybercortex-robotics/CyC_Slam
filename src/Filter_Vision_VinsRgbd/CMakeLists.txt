# Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
# Author: Sorin Mihai Grigorescu
#
# Baseline filter: VINS-RGBD (Shan et al., Sensors 2019), https://github.com/STAR-Center/VINS-RGBD
# Mode: RGB-D-inertial sliding window odometry (VINS-Mono extended with depth). No loop closure node.
#
# VINS-RGBD is GPLv3: this filter is for evaluation only and must not be distributed with the CyC libraries.
#
# Upstream is a set of ROS packages. ROS is not needed here: the algorithm sources are compiled against the small
# stand-in headers of src/ros_stub, and the two node files are replaced by the adapter (see CVinsRgbdAdapter.cpp).
#
# System packages needed (Debian / Ubuntu): libboost-dev (headers), and Ceres as for Filter_Vision_GraphSense.

set(FILTER_NAME Filter_Vision_VinsRgbd)

include(${CMAKE_CURRENT_SOURCE_DIR}/../baselines_common/cmake/CycBaselines.cmake)
cyc_baselines_begin()

# ---------------------------------------------------------------------------------------------------------- Source
# The repository has no release tags: pinned to the commit the wrapper was written against.
cyc_baselines_fetch(VINSRGBD
    https://github.com/STAR-Center/VINS-RGBD.git
    7770d77bb0b45a4a16333349146d96ab6f46f7df
    7770d77bb0b45a4a16333349146d96ab6f46f7df)

# VINS-RGBD is written against the non-templated Sophus of 2014 (its README: "git checkout a621ff")
cyc_baselines_fetch(VINSRGBD_SOPHUS
    https://github.com/strasdat/Sophus.git
    a621ff2e56c56c839a6c40418d42c3c254424b5c
    a621ff2e56c56c839a6c40418d42c3c254424b5c)

set(VINS ${VINSRGBD_SOURCE_DIR})
set(STUB ${CMAKE_CURRENT_SOURCE_DIR}/src/ros_stub)

find_package(Boost REQUIRED)    # headers only (camera models)

# --------------------------------------------------------------------------------------------------------- ROS stub
# The logging behind the stub's ROS_* macros: into the CyC log, through cyc_baselines::log_line() (BaselineLog.h),
# which CBaselineFilter.cpp defines in the filter library
cyc_baselines_algorithm_library(vinsrgbd_ros_stub
    CXX_STANDARD 14
    SOURCES
        src/ros_stub/ros_log.cpp
    INCLUDES
        ${STUB}
        ${CYC_BASELINES_DIR})

# ---------------------------------------------------------------------------------------------------------- Sophus
# Only the two classes the estimator names (so2.cpp of that revision does not compile with current compilers)
cyc_baselines_algorithm_library(vinsrgbd_sophus
    CXX_STANDARD 14
    SOURCES
        ${VINSRGBD_SOPHUS_SOURCE_DIR}/sophus/so3.cpp
        ${VINSRGBD_SOPHUS_SOURCE_DIR}/sophus/se3.cpp
    INCLUDES
        ${VINSRGBD_SOPHUS_SOURCE_DIR})
cyc_baselines_eigen(vinsrgbd_sophus)

# ---------------------------------------------------------------------------------------------------- Camera model
# camodocal camera models, without the calibration tool and its chessboard detector
cyc_baselines_algorithm_library(vinsrgbd_camera_model
    CXX_STANDARD 14
    SOURCES
        ${VINS}/camera_model/src/camera_models/Camera.cc
        ${VINS}/camera_model/src/camera_models/CameraFactory.cc
        ${VINS}/camera_model/src/camera_models/CostFunctionFactory.cc
        ${VINS}/camera_model/src/camera_models/PinholeCamera.cc
        ${VINS}/camera_model/src/camera_models/CataCamera.cc
        ${VINS}/camera_model/src/camera_models/EquidistantCamera.cc
        ${VINS}/camera_model/src/camera_models/ScaramuzzaCamera.cc
        ${VINS}/camera_model/src/gpl/gpl.cc
        ${VINS}/camera_model/src/gpl/EigenQuaternionParameterization.cc
    INCLUDES
        ${VINS}/camera_model/include)
cyc_baselines_eigen(vinsrgbd_camera_model)
cyc_baselines_opencv(vinsrgbd_camera_model)
cyc_baselines_ceres(vinsrgbd_camera_model)
target_link_libraries(vinsrgbd_camera_model PUBLIC Boost::boost)

# -------------------------------------------------------------------------------------------------- Feature tracker
# Upstream's tracker class plus the bridge that replaces its node and its parameter reader. Its headers stay
# private to this library: they declare globals that clash with the estimator's (see VinsFeatureTrackerBridge.h).
cyc_baselines_algorithm_library(vinsrgbd_feature_tracker
    CXX_STANDARD 14
    SOURCES
        ${VINS}/feature_tracker/src/feature_tracker.cpp
        src/VinsFeatureTrackerBridge.cpp)
target_include_directories(vinsrgbd_feature_tracker PRIVATE
    ${STUB}
    ${VINS}/feature_tracker/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src)
# ROW and COL are int here and double in the estimator: renamed on this side, so that both can be linked together
target_compile_definitions(vinsrgbd_feature_tracker PRIVATE ROW=CYC_VINS_FT_ROW COL=CYC_VINS_FT_COL)
target_link_libraries(vinsrgbd_feature_tracker PUBLIC vinsrgbd_camera_model vinsrgbd_ros_stub)
cyc_baselines_opencv(vinsrgbd_feature_tracker)

# -------------------------------------------------------------------------------------------------------- Estimator
# initial_sfm.cpp writes one message of the initialization with printf() ("unstable features tracking": too few 2D-3D
# matches for the PnP of a window frame), out of reach of the stub's macros. That file is compiled from a copy in the
# build tree where the message is a ROS_INFO, as its neighbours are (the file includes no ROS header upstream, so the
# copy also includes the stub's). Written only when its content changes.
set(VINS_SFM_SOURCE ${VINS}/vins_estimator/src/initial/initial_sfm.cpp)
set(VINS_SFM_COPY   ${CMAKE_CURRENT_BINARY_DIR}/vins_patched/initial_sfm.cpp)
file(READ ${VINS_SFM_SOURCE} _vins_sfm_text)
string(REPLACE
    "printf(\"unstable features tracking, please slowly move you device!\\n\");"
    "ROS_INFO(\"unstable features tracking, please slowly move you device!\");"
    _vins_sfm_patched "${_vins_sfm_text}")
if ("${_vins_sfm_patched}" STREQUAL "${_vins_sfm_text}")
    message(WARNING "Filter_Vision_VinsRgbd: the printf() of initial_sfm.cpp was not found; the file is compiled as it is, and its message goes to stdout.")
else()
    set(_vins_sfm_patched "// Copy made by src/Filter_Vision_VinsRgbd/CMakeLists.txt: one printf() replaced by ROS_INFO()\n#include \"ros/ros.h\"\n${_vins_sfm_patched}")
endif()
file(WRITE ${VINS_SFM_COPY}.in "${_vins_sfm_patched}")
configure_file(${VINS_SFM_COPY}.in ${VINS_SFM_COPY} COPYONLY)

# The sources of upstream's vins_estimator target, without its node, its ROS visualization and its parameter reader
cyc_baselines_algorithm_library(vinsrgbd_estimator
    CXX_STANDARD 14
    SOURCES
        ${VINS}/vins_estimator/src/estimator.cpp
        ${VINS}/vins_estimator/src/feature_manager.cpp
        ${VINS}/vins_estimator/src/factor/pose_local_parameterization.cpp
        ${VINS}/vins_estimator/src/factor/projection_factor.cpp
        ${VINS}/vins_estimator/src/factor/projection_td_factor.cpp
        ${VINS}/vins_estimator/src/factor/marginalization_factor.cpp
        ${VINS}/vins_estimator/src/utility/utility.cpp
        ${VINS}/vins_estimator/src/initial/solve_5pts.cpp
        ${VINS}/vins_estimator/src/initial/initial_aligment.cpp
        ${VINS_SFM_COPY}
        ${VINS}/vins_estimator/src/initial/initial_ex_rotation.cpp
        src/VinsEstimatorParameters.cpp
    INCLUDES
        ${STUB}
        ${VINS}/vins_estimator/src)
# The copy of initial_sfm.cpp includes "initial_sfm.h" from upstream's folder
target_include_directories(vinsrgbd_estimator PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src ${VINS}/vins_estimator/src/initial)
cyc_baselines_eigen(vinsrgbd_estimator)
cyc_baselines_opencv(vinsrgbd_estimator)
cyc_baselines_ceres(vinsrgbd_estimator)
target_link_libraries(vinsrgbd_estimator PUBLIC vinsrgbd_sophus vinsrgbd_ros_stub pthread)

# ---------------------------------------------------------------------------------------------------------- Filter
cyc_baselines_add_filter(${FILTER_NAME}
    FILTER_SOURCE           src/CVinsRgbdFilter.cpp
    ADAPTER_SOURCES         src/CVinsRgbdAdapter.cpp
    ADAPTER_LIBS            vinsrgbd_estimator vinsrgbd_feature_tracker
    ADAPTER_CXX_STANDARD    14)

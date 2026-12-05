# Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
# Author: Sorin Mihai Grigorescu
#
# Baseline filter: OKVIS2 (Leutenegger, "OKVIS2: Realtime Scalable Visual-Inertial SLAM with Loop Closure", arXiv 2022),
# https://github.com/ethz-mrl/okvis2
# Mode: monocular-inertial. Keyframe-based VI-SLAM: BRISK features, a sliding-window factor graph with IMU terms,
# DBoW2 place recognition and pose-graph loop closure in the background. The depth image is not used: okvis2 parses
# the depth settings of its configuration (camera_type +depth, slam_use okvis-depth / okvis-virtual), but no part of its
# estimator reads them.
#
# OKVIS2 is BSD-3 licensed. It brings Ceres 2.2.0, BRISK, DBoW2 and OpenGV as git submodules.
#
# As RTAB-Map, okvis2 is built by its own CMake project: configured, built and installed into the build tree the first
# time this file is processed (Ceres included: allow for a while), then linked from there. Its static libraries are
# linked by their paths rather than through find_package(okvis): the package configuration okvis2 installs does not
# work as it stands (empty PACKAGE_NAME, DBoW2 and OpenGV targets never imported, Boost components missing), and a
# find_package(Ceres) here would leave a Ceres_DIR of the bundled Ceres 2.2 in the cache, where the CyC SLAM filter's own
# find_package(Ceres) could pick it up. Linked statically and hidden (-Wl,--exclude-libs,ALL), the bundled Ceres, DBoW2
# and BRISK do not meet the copies other filters bring into the same process.
#
# System packages needed (Debian / Ubuntu): libgoogle-glog-dev libgflags-dev liblapack-dev libblas-dev
# libsuitesparse-dev libboost-filesystem-dev libeigen3-dev, and OpenCV as for CycCore.

set(FILTER_NAME Filter_Vision_Okvis2)

include(${CMAKE_CURRENT_SOURCE_DIR}/../baselines_common/cmake/CycBaselines.cmake)
cyc_baselines_begin()

# ---------------------------------------------------------------------------------------------------------- Source
# No release tags upstream: the commit is pinned (main of 2025-12-11). The fetch brings the submodules with it.
set(OKVIS2_COMMIT a2ea00688cd10988aae7bd52ab7935ce9a657ec0)
cyc_baselines_fetch(OKVIS2
    https://github.com/ethz-mrl/okvis2.git
    ${OKVIS2_COMMIT}
    ${OKVIS2_COMMIT})

if (NOT EXISTS "${OKVIS2_SOURCE_DIR}/external/ceres-solver/CMakeLists.txt")
    message(FATAL_ERROR "Baselines: the okvis2 submodules are missing in ${OKVIS2_SOURCE_DIR}. "
                        "Run 'git submodule update --init --recursive' there, or delete it to download it again.")
endif()

# ----------------------------------------------------------------------------------------------------------- Build
# OKVIS2 and its adapter are compiled against the same Eigen (the Eigen members of okvis2's types cross between them)
# and the OpenCV CycCore is linked with (cv::Mat objects pass between the two inside one process)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED COMPONENTS filesystem)
find_package(Threads REQUIRED)
cyc_baselines_opencv_dir(CYC_OKVIS2_OPENCV_DIR)

set(OKVIS2_INSTALL_DIR "${CMAKE_BINARY_DIR}/_baselines/okvis2/install")

cyc_baselines_build_external(okvis2 "${OKVIS2_SOURCE_DIR}" "${OKVIS2_INSTALL_DIR}"
    -DOpenCV_DIR=${CYC_OKVIS2_OPENCV_DIR}
    -DEigen3_DIR=${Eigen3_DIR}
    # Static and position independent: linked into the filter library
    -DBUILD_SHARED_LIBS=OFF
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON
    # Library only
    -DBUILD_APPS=OFF
    -DBUILD_TESTS=OFF
    -DBUILD_ROS2=OFF
    # No sensor drivers: the data comes from the CyC camera and IMU filters
    -DHAVE_LIBREALSENSE=OFF
    # No LibTorch: without it there is no keypoint segmentation CNN (frontend_parameters.use_cnn, e.g. sky removal)
    -DUSE_NN=OFF
    -DUSE_GPU=OFF
    # The bundled Ceres 2.2.0: CPU only, the library only
    -DUSE_CUDA=OFF
    -DBUILD_TESTING=OFF
    -DBUILD_EXAMPLES=OFF
    -DBUILD_BENCHMARKS=OFF
    -DPROVIDE_UNINSTALL_TARGET=OFF
    # The bundled BRISK and DBoW2: no demos
    -DBRISK_BUILD_DEMO=OFF
    -DBUILD_Demo=OFF)

# ------------------------------------------------------------------------------------------------ Installed libraries
# Users before what they use. On the link line they are grouped as well, so that a dependency okvis2's CMake files do
# not declare cannot leave a symbol unresolved.
set(OKVIS2_ARCHIVE_NAMES
    okvis_multisensor_processing okvis_frontend okvis_ceres okvis_common okvis_cv okvis_timing okvis_time
    DBoW2 opengv brisk agast ceres)

set(OKVIS2_ARCHIVES "")
foreach(_name ${OKVIS2_ARCHIVE_NAMES})
    set(_archive "")
    # Ceres appends -debug to its library name in Debug builds
    foreach(_candidate lib/lib${_name}.a lib64/lib${_name}.a lib/lib${_name}-debug.a lib64/lib${_name}-debug.a)
        if (NOT _archive AND EXISTS "${OKVIS2_INSTALL_DIR}/${_candidate}")
            set(_archive "${OKVIS2_INSTALL_DIR}/${_candidate}")
        endif()
    endforeach()
    if (NOT _archive)
        message(FATAL_ERROR "Baselines: lib${_name}.a is not in ${OKVIS2_INSTALL_DIR}/lib. Check the okvis2 build output "
                            "above; delete ${OKVIS2_INSTALL_DIR} to build it again.")
    endif()
    list(APPEND OKVIS2_ARCHIVES "${_archive}")
endforeach()

# Ceres links METIS when it finds it
find_library(CYC_OKVIS2_METIS_LIBRARY NAMES metis)
set(OKVIS2_METIS "")
if (CYC_OKVIS2_METIS_LIBRARY)
    set(OKVIS2_METIS "${CYC_OKVIS2_METIS_LIBRARY}")
endif()

# okvis2 as one target: the installed headers (okvis, ceres), the archives, then the shared system libraries they use.
# The system libraries come after the archives: a shared library named before the code that needs it is dropped by
# --as-needed.
add_library(okvis2_core INTERFACE)
target_include_directories(okvis2_core SYSTEM INTERFACE "${OKVIS2_INSTALL_DIR}/include")
target_compile_features(okvis2_core INTERFACE cxx_std_17)
if (CyC_OPENCV_LIBRARY_PATH)
    target_link_directories(okvis2_core INTERFACE ${CyC_OPENCV_LIBRARY_PATH})
endif()
target_link_libraries(okvis2_core INTERFACE
    -Wl,--start-group ${OKVIS2_ARCHIVES} -Wl,--end-group
    ${CyC_OPENCV_WORLD}
    Boost::filesystem
    glog gflags
    spqr cholmod ccolamd camd colamd amd suitesparseconfig ${OKVIS2_METIS}
    lapack blas
    Eigen3::Eigen
    Threads::Threads)

# ---------------------------------------------------------------------------------------------------------- Filter
cyc_baselines_add_filter(${FILTER_NAME}
    FILTER_SOURCE           src/COkvis2Filter.cpp
    ADAPTER_SOURCES         src/COkvis2Adapter.cpp
    ADAPTER_LIBS            okvis2_core
    ADAPTER_DEFINITIONS     OKVIS2_DEFAULT_VOCABULARY="${OKVIS2_SOURCE_DIR}/resources/small_voc.yml.gz"
    ADAPTER_CXX_STANDARD    17)

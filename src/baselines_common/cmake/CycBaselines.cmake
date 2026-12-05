# Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
# Author: Sorin Mihai Grigorescu
#
# Helpers shared by the baseline filters (Filter_Vision_OrbSlam3, Filter_Vision_OpenVins, Filter_Vision_VinsRgbd,
# Filter_Vision_RtabMap, Filter_Vision_Okvis2). Each of them wraps a competing SLAM / VIO algorithm whose source is
# downloaded at configure time, so that none of it lives in this repository.
#
# The baselines are EVALUATION ONLY. ORB-SLAM3, OpenVINS and VINS-RGBD are GPLv3: a filter library linking them is
# covered by the GPL as soon as it is handed to someone else. Build them for benchmarking, never ship them.
#
# Linux only (the algorithms are developed for Linux; the top CMakeLists.txt adds these filters under if (UNIX)).

include_guard(GLOBAL)
include(FetchContent)
include(ProcessorCount)

set(CYC_BASELINES_DIR "${CMAKE_CURRENT_LIST_DIR}/.." CACHE INTERNAL "Folder of the code shared by the baseline filters")
get_filename_component(CYC_BASELINES_DIR "${CYC_BASELINES_DIR}" ABSOLUTE)
set(CYC_BASELINES_DIR "${CYC_BASELINES_DIR}" CACHE INTERNAL "Folder of the code shared by the baseline filters")

# ------------------------------------------------------------------------------------------------------------------
# cyc_baselines_begin()
#
# To be called first in the CMakeLists.txt of a baseline filter. The include and link directories set by the top
# CMakeLists.txt for the CyC code (3rdParty Eigen, Boost 1.78 headers, ...) are dropped for the targets of this
# folder: the algorithm must be compiled against the libraries it is linked with, not against the headers of
# another version that happen to be first on the include path. Every target below states what it needs.
# ------------------------------------------------------------------------------------------------------------------
macro(cyc_baselines_begin)
    if (CMAKE_VERSION VERSION_LESS 3.14)
        message(FATAL_ERROR "The baseline filters need CMake 3.14 or newer (found ${CMAKE_VERSION}).")
    endif()
    if (NOT UNIX)
        message(FATAL_ERROR "The baseline filters are Linux only.")
    endif()

    set_directory_properties(PROPERTIES INCLUDE_DIRECTORIES "")
    set_directory_properties(PROPERTIES LINK_DIRECTORIES "")

    # The warnings of the algorithms' code are theirs
    set(CYC_BASELINE_QUIET_FLAGS -w)
endmacro()

# ------------------------------------------------------------------------------------------------------------------
# cyc_baselines_fetch(<name> <git url> <tag> <expected commit>)
#
# Downloads a repository without adding it to the build (its own CMakeLists.txt is not used: the baseline filter
# compiles the sources it needs with this project's flags). Sets <name>_SOURCE_DIR in the caller's scope.
# <tag> is cloned shallow; <expected commit> is what that tag pointed to when the filter was written, and a
# mismatch is reported: results in a paper must come from a known revision.
# ------------------------------------------------------------------------------------------------------------------
function(cyc_baselines_fetch _name _url _tag _expected_commit)
    string(TOLOWER "${_name}" _lc_name)

    # A tag or branch can be cloned shallow, a bare commit hash cannot
    set(_shallow TRUE)
    if ("${_tag}" MATCHES "^[0-9a-f]+$")
        string(LENGTH "${_tag}" _tag_length)
        if (_tag_length EQUAL 40)
            set(_shallow FALSE)
        endif()
    endif()

    message(STATUS "Baselines: fetching ${_name} (${_tag}) from ${_url} ...")
    if (CMAKE_VERSION VERSION_LESS 3.18)
        FetchContent_Declare(${_lc_name}
            GIT_REPOSITORY ${_url}
            GIT_TAG        ${_tag}
            GIT_SHALLOW    ${_shallow}
            GIT_PROGRESS   TRUE)
        FetchContent_GetProperties(${_lc_name})
        if (NOT ${_lc_name}_POPULATED)
            FetchContent_Populate(${_lc_name})
        endif()
    else()
        # SOURCE_SUBDIR names a folder without CMakeLists.txt: the content is populated, nothing is added to the build
        FetchContent_Declare(${_lc_name}
            GIT_REPOSITORY ${_url}
            GIT_TAG        ${_tag}
            GIT_SHALLOW    ${_shallow}
            GIT_PROGRESS   TRUE
            SOURCE_SUBDIR  cyc_baselines_not_a_cmake_folder)
        FetchContent_MakeAvailable(${_lc_name})
    endif()

    set(_source_dir "${${_lc_name}_SOURCE_DIR}")
    if (NOT EXISTS "${_source_dir}")
        message(FATAL_ERROR "Baselines: ${_name} could not be downloaded to '${_source_dir}'.")
    endif()

    find_package(Git QUIET)
    if (GIT_FOUND AND NOT "${_expected_commit}" STREQUAL "")
        execute_process(COMMAND ${GIT_EXECUTABLE} rev-parse HEAD
            WORKING_DIRECTORY "${_source_dir}"
            OUTPUT_VARIABLE _commit
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET)
        if ("${_commit}" STREQUAL "${_expected_commit}")
            message(STATUS "Baselines: ${_name} at commit ${_commit}")
        else()
            message(WARNING "Baselines: ${_name} is at commit '${_commit}', but '${_expected_commit}' was expected for '${_tag}'. "
                            "The upstream tag moved: check the wrapper against the new source and note the commit used.")
        endif()
    endif()

    set(${_name}_SOURCE_DIR "${_source_dir}" PARENT_SCOPE)
endfunction()

# ------------------------------------------------------------------------------------------------------------------
# cyc_baselines_opencv(<target>)
#
# The algorithm and the CyC libraries exchange cv::Mat objects inside one process, so both must use the very same
# OpenCV: the one CycCore is linked with (the 3rdParty build, or the system one).
# ------------------------------------------------------------------------------------------------------------------
function(cyc_baselines_opencv _target)
    target_include_directories(${_target} SYSTEM PUBLIC ${CyC_OPENCV_INCLUDE_PATH})
    if (CyC_OPENCV_LIBRARY_PATH)
        target_link_directories(${_target} PUBLIC ${CyC_OPENCV_LIBRARY_PATH})
    endif()
    target_link_libraries(${_target} PUBLIC ${CyC_OPENCV_WORLD})
endfunction()

# ------------------------------------------------------------------------------------------------------------------
# cyc_baselines_opencv_dir(<out var>)
#
# A folder with an OpenCVConfig.cmake describing that same OpenCV, for an algorithm built by its own CMake project
# (RTAB-Map). The 3rdParty Linux x64 build of OpenCV comes as headers + libopencv_world.so without CMake files, so
# a minimal package description is written for it.
# ------------------------------------------------------------------------------------------------------------------
function(cyc_baselines_opencv_dir _out_var)
    set(_dir "")

    if (CyC_OPENCV_LIBRARY_PATH AND EXISTS "${CyC_OPENCV_LIBRARY_PATH}/cmake/opencv4/OpenCVConfig.cmake")
        # 3rdParty build that brought its CMake files (ARM)
        set(_dir "${CyC_OPENCV_LIBRARY_PATH}/cmake/opencv4")
    elseif (CyC_OPENCV_LIBRARY_PATH AND EXISTS "${CyC_OPENCV_LIBRARY_PATH}/libopencv_world.so")
        # 3rdParty build without CMake files
        set(_dir "${CMAKE_BINARY_DIR}/_baselines/opencv_config")
        string(REPLACE "." ";" _version_list "${CyC_OPENCV_VERSION}")
        list(GET _version_list 0 _major)
        list(GET _version_list 1 _minor)
        list(GET _version_list 2 _patch)

        file(WRITE "${_dir}/OpenCVConfig.cmake"
"# Generated by CycBaselines.cmake: the OpenCV that CycCore is linked with (3rdParty opencv_world).
set(OpenCV_FOUND TRUE)
set(OpenCV_VERSION \"${CyC_OPENCV_VERSION}\")
set(OpenCV_VERSION_MAJOR ${_major})
set(OpenCV_VERSION_MINOR ${_minor})
set(OpenCV_VERSION_PATCH ${_patch})
set(OpenCV_INCLUDE_DIRS \"${CyC_OPENCV_INCLUDE_PATH}\")
set(OpenCV_LIBS \"${CyC_OPENCV_LIBRARY_PATH}/libopencv_world.so\")
set(OpenCV_LIBRARIES \${OpenCV_LIBS})
set(OpenCV_LIB_COMPONENTS opencv_world)
# The modules RTAB-Map requires are part of opencv_world; its optional ones (xfeatures2d, nonfree, cuda, aruco) are
# reported as absent, so that it is built on the plain feature set.
set(_cyc_opencv_modules core imgproc imgcodecs highgui stitching photo video videoio calib3d features2d flann)
foreach(_cyc_component \${OpenCV_FIND_COMPONENTS})
    list(FIND _cyc_opencv_modules \${_cyc_component} _cyc_index)
    if (_cyc_index GREATER -1)
        set(OpenCV_\${_cyc_component}_FOUND TRUE)
    else()
        set(OpenCV_\${_cyc_component}_FOUND FALSE)
    endif()
endforeach()
")
        file(WRITE "${_dir}/OpenCVConfig-version.cmake"
"set(PACKAGE_VERSION \"${CyC_OPENCV_VERSION}\")
if (PACKAGE_VERSION VERSION_LESS PACKAGE_FIND_VERSION)
    set(PACKAGE_VERSION_COMPATIBLE FALSE)
else()
    if (PACKAGE_FIND_VERSION_MAJOR AND NOT \"\${PACKAGE_FIND_VERSION_MAJOR}\" STREQUAL \"${_major}\")
        set(PACKAGE_VERSION_COMPATIBLE FALSE)
    else()
        set(PACKAGE_VERSION_COMPATIBLE TRUE)
    endif()
    if (PACKAGE_FIND_VERSION STREQUAL PACKAGE_VERSION)
        set(PACKAGE_VERSION_EXACT TRUE)
    endif()
endif()
")
    else()
        # System OpenCV
        find_package(OpenCV QUIET)
        if (OpenCV_FOUND AND OpenCV_DIR)
            set(_dir "${OpenCV_DIR}")
        endif()
    endif()

    if ("${_dir}" STREQUAL "")
        message(FATAL_ERROR "Baselines: no OpenCV package description found for the OpenCV used by CycCore "
                            "(include: '${CyC_OPENCV_INCLUDE_PATH}', lib: '${CyC_OPENCV_LIBRARY_PATH}').")
    endif()
    set(${_out_var} "${_dir}" PARENT_SCOPE)
endfunction()

# ------------------------------------------------------------------------------------------------------------------
# cyc_baselines_eigen(<target>)
#
# The Eigen the CyC code is compiled with. Some algorithms write <eigen3/Eigen/Dense>; compat/eigen3 forwards those
# includes to this same Eigen instead of whatever /usr/include/eigen3 holds.
# ------------------------------------------------------------------------------------------------------------------
function(cyc_baselines_eigen _target)
    target_include_directories(${_target} SYSTEM PUBLIC
        ${CYC_BASELINES_DIR}/compat
        ${CyC_Eigen_PATH})
endfunction()

# ------------------------------------------------------------------------------------------------------------------
# cyc_baselines_ceres(<target>)
#
# Ceres exactly as Filter_Vision_GraphSense uses it: the 3rdParty headers and libraries when they are there, the
# system installation otherwise, and the same list of libraries on the link line.
# ------------------------------------------------------------------------------------------------------------------
function(cyc_baselines_ceres _target)
    set(_ceres_version "2.1.0")
    set(_ceres_path "${CyC_THIRD_PARTY}/libceres/${_ceres_version}")

    # The library is linked by its full path: a link directory set here does not reach the filter's link line, since
    # the algorithm library is linked PRIVATE into the (static) adapter, so a bare "-lceres" would not be found there.
    set(_ceres_lib ceres)
    if (EXISTS "${_ceres_path}/include")
        target_include_directories(${_target} SYSTEM PUBLIC "${_ceres_path}/include")
        set(_ceres_lib_dir "${_ceres_path}/${CyC_LIBS_BINARY_KEY}/lib")
        if (EXISTS "${_ceres_lib_dir}/libceres.so")
            set(_ceres_lib "${_ceres_lib_dir}/libceres.so")
        elseif (EXISTS "${_ceres_lib_dir}/libceres.a")
            set(_ceres_lib "${_ceres_lib_dir}/libceres.a")
        endif()
    else()
        find_package(Ceres REQUIRED)
        target_include_directories(${_target} SYSTEM PUBLIC ${CERES_INCLUDE_DIRS})
    endif()

    target_link_libraries(${_target} PUBLIC
        ${_ceres_lib} glog
        cxsparse cholmod suitesparseconfig ccolamd colamd camd amd
        lapack openblas
        pthread)

    # ceres::LocalParameterization was removed in Ceres 2.2. The header below puts it back on top of ceres::Manifold
    # for the algorithms still written against it (it is a no-op for Ceres < 2.2). PUBLIC: the adapter includes the
    # algorithm's headers and needs it as well. "SHELL:" keeps CMake from merging repeated -include options.
    target_compile_options(${_target} PUBLIC "SHELL:-include ${CYC_BASELINES_DIR}/compat/ceres_local_parameterization_compat.h")
endfunction()

# ------------------------------------------------------------------------------------------------------------------
# cyc_baselines_algorithm_library(<target> SOURCES ... [INCLUDES ...] [CXX_STANDARD n])
#
# Static library made of an algorithm's own sources, compiled with this project's build type and flags (so that the
# timing comparison is between equally optimized binaries) and with its warnings silenced.
# ------------------------------------------------------------------------------------------------------------------
function(cyc_baselines_algorithm_library _target)
    cmake_parse_arguments(ARG "" "CXX_STANDARD" "SOURCES;INCLUDES" ${ARGN})
    if (NOT ARG_CXX_STANDARD)
        set(ARG_CXX_STANDARD 14)
    endif()

    add_library(${_target} STATIC ${ARG_SOURCES})
    if (ARG_INCLUDES)
        target_include_directories(${_target} SYSTEM PUBLIC ${ARG_INCLUDES})
    endif()
    target_compile_options(${_target} PRIVATE ${CYC_BASELINE_QUIET_FLAGS})
    set_target_properties(${_target} PROPERTIES
        POSITION_INDEPENDENT_CODE ON
        CXX_STANDARD ${ARG_CXX_STANDARD}
        CXX_STANDARD_REQUIRED ON
        CXX_EXTENSIONS ON)
endfunction()

# ------------------------------------------------------------------------------------------------------------------
# cyc_baselines_add_filter(<filter name>
#     FILTER_SOURCE  <the .cpp with getFilterType() / createFilter()>
#     ADAPTER_SOURCES <the adapter .cpp files, which include the algorithm's headers and no CyC header>
#     [ADAPTER_INCLUDES ...] [ADAPTER_LIBS ...] [ADAPTER_DEFINITIONS ...] [ADAPTER_CXX_STANDARD n])
#
# Builds lib<filter name>.so into the filters folder:
#   <filter name>_adapter (static) : the adapter, compiled against the algorithm
#   <filter name>         (shared) : CBaselineFilter + FILTER_SOURCE, compiled against CycCore / CycToolkit
# ------------------------------------------------------------------------------------------------------------------
function(cyc_baselines_add_filter _name)
    cmake_parse_arguments(ARG "" "FILTER_SOURCE;ADAPTER_CXX_STANDARD" "ADAPTER_SOURCES;ADAPTER_INCLUDES;ADAPTER_LIBS;ADAPTER_DEFINITIONS" ${ARGN})
    if (NOT ARG_ADAPTER_CXX_STANDARD)
        set(ARG_ADAPTER_CXX_STANDARD 14)
    endif()

    # ---- Adapter: algorithm side
    # The algorithm's libraries are linked PRIVATE: their include directories and compile options reach the adapter,
    # while the filter below only inherits them on its link line.
    add_library(${_name}_adapter STATIC ${ARG_ADAPTER_SOURCES})
    target_include_directories(${_name}_adapter PRIVATE ${CYC_BASELINES_DIR} ${ARG_ADAPTER_INCLUDES})
    target_compile_definitions(${_name}_adapter PRIVATE ${ARG_ADAPTER_DEFINITIONS})
    target_link_libraries(${_name}_adapter PRIVATE ${ARG_ADAPTER_LIBS})
    cyc_baselines_opencv(${_name}_adapter)
    set_target_properties(${_name}_adapter PROPERTIES
        POSITION_INDEPENDENT_CODE ON
        CXX_STANDARD ${ARG_ADAPTER_CXX_STANDARD}
        CXX_STANDARD_REQUIRED ON)

    # ---- Filter: CyC side
    add_library(${_name} SHARED
        ${CYC_BASELINES_DIR}/BaselineTypes.h
        ${CYC_BASELINES_DIR}/IBaselineAdapter.h
        ${CYC_BASELINES_DIR}/CBaselineFilter.h
        ${CYC_BASELINES_DIR}/CBaselineFilter.cpp
        ${ARG_FILTER_SOURCE})

    target_include_directories(${_name} PRIVATE
        ${CYC_BASELINES_DIR}
        ${CMAKE_SOURCE_DIR}/CyC_inference/src/cyc_core/src
        ${CMAKE_SOURCE_DIR}/CyC_inference/src/cyc_toolkit/src
        ${CyC_THIRD_PARTY_INCLUDE_DIRECTORIES})

    target_link_directories(${_name} PRIVATE ${CyC_THIRD_PARTY_LIBRARY_DIRECTORIES})

    target_link_libraries(${_name} PRIVATE
        ${_name}_adapter
        CycCore
        CycToolkit
        ${CyC_OPENCV_WORLD}
        config++
        pthread)

    # As the other filters do on Linux, where spdlog comes with an external fmt
    find_package(fmt CONFIG QUIET)
    if (fmt_FOUND)
        target_link_libraries(${_name} PRIVATE fmt::fmt)
    endif()

    # The algorithm is linked statically into the filter and its symbols are kept out of the dynamic symbol table.
    # CycCore loads every filter library of the filters folder into one process: two libraries exporting, say, two
    # different DBoW2 or g2o builds under the same names must not see each other.
    target_link_options(${_name} PRIVATE -Wl,--exclude-libs,ALL)

    set_target_properties(${_name} PROPERTIES
        CXX_STANDARD 17
        CXX_STANDARD_REQUIRED ON
        LIBRARY_OUTPUT_DIRECTORY "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}")
    foreach(_config DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
        set_target_properties(${_name} PROPERTIES
            LIBRARY_OUTPUT_DIRECTORY_${_config} "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
            RUNTIME_OUTPUT_DIRECTORY_${_config} "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}")
    endforeach()
endfunction()

# ------------------------------------------------------------------------------------------------------------------
# cyc_baselines_build_external(<name> <source dir> <install dir> [cmake arguments ...])
#
# Configures, builds and installs an algorithm that has to be built by its own CMake project, at configure time of
# this one, into the build tree. Done once: a stamp file keyed on the arguments skips it afterwards.
# ------------------------------------------------------------------------------------------------------------------
function(cyc_baselines_build_external _name _source_dir _install_dir)
    set(_build_dir "${CMAKE_BINARY_DIR}/_baselines/${_name}/build")

    set(_args ${ARGN}
        -DCMAKE_INSTALL_PREFIX=${_install_dir}
        -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}
        -DCMAKE_C_COMPILER=${CMAKE_C_COMPILER}
        -DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER})
    if (CMAKE_TOOLCHAIN_FILE)
        list(APPEND _args -DCMAKE_TOOLCHAIN_FILE=${CMAKE_TOOLCHAIN_FILE})
    endif()
    if (CMAKE_PREFIX_PATH)
        # A list inside one command line argument: its separators are escaped
        string(REPLACE ";" "\\;" _prefix_path "${CMAKE_PREFIX_PATH}")
        list(APPEND _args "-DCMAKE_PREFIX_PATH=${_prefix_path}")
    endif()
    # The same rule as the top CMakeLists.txt: native tuning on ARM when not cross compiling
    if (CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|armv8|arm" AND NOT CMAKE_CROSSCOMPILING)
        list(APPEND _args -DCMAKE_C_FLAGS=-mcpu=native -DCMAKE_CXX_FLAGS=-mcpu=native)
    endif()

    string(MD5 _args_hash "${_source_dir};${_args}")
    set(_stamp "${_install_dir}/.cyc_baseline_built_${_args_hash}")
    if (EXISTS "${_stamp}")
        message(STATUS "Baselines: ${_name} already built in ${_install_dir}")
        return()
    endif()

    # Parallel jobs for building the third-party baseline libraries. All cores can freeze the machine (RTAB-Map
    # needs a lot of RAM per compiler process), so the default is 2. Set it to 0 to use every core.
    set(CYC_BASELINES_JOBS 2 CACHE STRING "Parallel jobs for building the baseline libraries (0 = all cores)")
    set(_jobs ${CYC_BASELINES_JOBS})
    if (_jobs EQUAL 0)
        ProcessorCount(_jobs)
        if (_jobs EQUAL 0)
            set(_jobs 6)
        endif()
    endif()

    message(STATUS "Baselines: configuring ${_name} (this happens once) ...")
    execute_process(
        COMMAND ${CMAKE_COMMAND} -S "${_source_dir}" -B "${_build_dir}" -G "${CMAKE_GENERATOR}" ${_args}
        RESULT_VARIABLE _result)
    if (NOT _result EQUAL 0)
        message(FATAL_ERROR "Baselines: configuring ${_name} failed (see the output above).")
    endif()

    message(STATUS "Baselines: building ${_name} with ${_jobs} jobs (this takes a while, and happens once) ...")
    execute_process(
        COMMAND ${CMAKE_COMMAND} --build "${_build_dir}" --target install --parallel ${_jobs}
        RESULT_VARIABLE _result)
    if (NOT _result EQUAL 0)
        message(FATAL_ERROR "Baselines: building ${_name} failed (see the output above).")
    endif()

    file(WRITE "${_stamp}" "${_args}\n")
endfunction()

# Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
# Author: Sorin Mihai Grigorescu
#
# CyC_GraphSense: downloads the prebuilt CyberCortex.AI runtime (App_CycCore), the GraphSense filter and the
# visualization filters from this repository's GitHub release, and optionally builds the sensor filters (CyC_Sensors)
# and the baseline filters (src/) used in the evaluation. Everything lands in bin/, filters in bin/filters.

cmake_minimum_required(VERSION 3.14)
project(CyC_GraphSense)
set(CMAKE_CXX_STANDARD 17)

######## BUILD OPTIMIZATION ########
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|armv8|arm" AND NOT CMAKE_CROSSCOMPILING)
    add_compile_options(-mcpu=native)
endif()
######## !BUILD OPTIMIZATION ########

######## USER DEFINED VARIABLES ########
# Folder for building the filters DLLs
set(CyC_FILTERS_PATH "filters")

# Folder with 3rdParty libraries (CyC_inference falls back to ./3rdParty when it does not exist)
get_filename_component(CyC_THIRD_PARTY "${CMAKE_SOURCE_DIR}/../core/3rdParty" ABSOLUTE)

# Define the OpenCV version
set(CyC_OPENCV_VERSION "4.9.0")

# Define the CUDA Toolkit SDK version
set(CyC_CUDA_VERSION "11.8")

# GraphSense release the runtime and the filters are downloaded from. They are built from the CyC_inference commit
# this repository pins, whose headers the filters built here from source use: update the tag together with the
# submodule.
set(CyC_GRAPHSENSE_RELEASE "v0.2.0")
set(CyC_GRAPHSENSE_URL "https://github.com/cybercortex-robotics/CyC_GraphSense/releases/download")
######## !USER DEFINED VARIABLES ########

if (NOT ANDROID)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY $<1:${CMAKE_SOURCE_DIR}/bin>)
    set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin)
    set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/lib)
endif (NOT ANDROID)

# CyberCortex inference engine. The runtime comes prebuilt with the GraphSense release (cyc_release below), so nothing
# here is built by default. The filters built here from source still use its headers, 3rdParty setup and
# add_cyc_filter(), and link its libraries: those are then compiled into the build folder, never over the prebuilt
# ones in bin/.
add_subdirectory(CyC_inference EXCLUDE_FROM_ALL)
foreach (_target CycCore CycToolkit qtplot App_CycCore)
    if (TARGET ${_target})
        set_target_properties(${_target} PROPERTIES
            LIBRARY_OUTPUT_DIRECTORY "$<1:${CMAKE_BINARY_DIR}/cyc_inference>"
            RUNTIME_OUTPUT_DIRECTORY "$<1:${CMAKE_BINARY_DIR}/cyc_inference>")
    endif ()
endforeach ()

if (NOT ANDROID)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY $<1:${CMAKE_SOURCE_DIR}/bin>)
    set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin)
    set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/lib)
endif (NOT ANDROID)

# Include 3rdParty directories
include_directories(${CyC_THIRD_PARTY_INCLUDE_DIRECTORIES})
include_directories(CyC_inference/src/cyc_toolkit/src)
include_directories(CyC_inference/src/cyc_core/src)

# Include 3rdParty library directories
link_directories(${CyC_THIRD_PARTY_LIBRARY_DIRECTORIES})

# ------------------------------------------------------------------------------------------------------------------
# cyc_release(<package> <filter name>)
#
# Downloads the standalone <package>-<platform>.zip from the GraphSense release and installs its bin/ into
# bin/: the runtime (App_CycCore; on Linux also libCycCore, libCycToolkit and libqtplot), the filter and the filters
# released with it in bin/filters, and the libraries they need. Its etc/ is not installed: this repository has its own.
# App_CycCoreTwin is made as a copy of App_CycCore. Done once per release tag: a stamp file in bin records the
# installed one. The zip is made by CyC_GraphSense_DEV/tools/release/package_release.cmake.
# <platform> is CyC_LIBS_BINARY_KEY, on Linux followed by this machine's distribution (<ID><VERSION_ID> of
# /etc/os-release, e.g. linux-gcc-x64-ubuntu24.04): the binaries run only on the release they are built on.
# ------------------------------------------------------------------------------------------------------------------
function(cyc_release _package _name)
    set(_platform "${CyC_LIBS_BINARY_KEY}")
    if (UNIX AND EXISTS "/etc/os-release")
        file(STRINGS "/etc/os-release" _os_release REGEX "^(ID|VERSION_ID)=")
        set(_id "")
        set(_version "")
        foreach (_line IN LISTS _os_release)
            if (_line MATCHES "^ID=\"?([^\"]*)\"?$")
                set(_id "${CMAKE_MATCH_1}")
            elseif (_line MATCHES "^VERSION_ID=\"?([^\"]*)\"?$")
                set(_version "${CMAKE_MATCH_1}")
            endif()
        endforeach()
        set(_platform "${_platform}-${_id}${_version}")
    endif()
    set(_asset "${_package}-${_platform}.zip")
    set(_url "${CyC_GRAPHSENSE_URL}/${CyC_GRAPHSENSE_RELEASE}/${_asset}")
    set(_bin_dir "${CMAKE_SOURCE_DIR}/bin")
    set(_app "App_CycCore${CMAKE_EXECUTABLE_SUFFIX}")
    set(_filter "${CyC_FILTERS_PATH}/${CMAKE_SHARED_LIBRARY_PREFIX}${_name}${CMAKE_SHARED_LIBRARY_SUFFIX}")
    set(_stamp "${_bin_dir}/.${_package}.release")

    if (EXISTS "${_stamp}" AND EXISTS "${_bin_dir}/${_app}" AND EXISTS "${_bin_dir}/${_filter}")
        file(READ "${_stamp}" _installed)
        string(STRIP "${_installed}" _installed)
        if ("${_installed}" STREQUAL "${_url}")
            message(STATUS "${_name}: release ${CyC_GRAPHSENSE_RELEASE} already installed")
            return()
        endif()
    endif()

    set(_zip "${CMAKE_BINARY_DIR}/_release/${_asset}")
    message(STATUS "${_name}: downloading ${_url} ...")
    file(DOWNLOAD "${_url}" "${_zip}" SHOW_PROGRESS STATUS _status)
    list(GET _status 0 _error)
    if (NOT _error EQUAL 0)
        list(GET _status 1 _message)
        file(REMOVE "${_zip}")
        message(FATAL_ERROR "${_name}: download of ${_url} failed (${_message}). "
                            "Is there a release asset for this platform and distribution (${_platform})? "
                            "The binaries run only on the distribution they are built on.")
    endif()

    set(_unpack_dir "${CMAKE_BINARY_DIR}/_release/${_package}")
    file(REMOVE_RECURSE "${_unpack_dir}")
    file(MAKE_DIRECTORY "${_unpack_dir}")
    execute_process(COMMAND ${CMAKE_COMMAND} -E tar xf "${_zip}"
        WORKING_DIRECTORY "${_unpack_dir}"
        RESULT_VARIABLE _result)
    set(_unpacked_bin "${_unpack_dir}/${_package}/bin")
    if (NOT _result EQUAL 0 OR NOT EXISTS "${_unpacked_bin}/${_app}" OR NOT EXISTS "${_unpacked_bin}/${_filter}")
        message(FATAL_ERROR "${_name}: ${_asset} could not be unpacked, or has no ${_package}/bin/${_app} "
                            "and ${_package}/bin/${_filter}")
    endif()

    file(MAKE_DIRECTORY "${_bin_dir}")
    file(COPY "${_unpacked_bin}/" DESTINATION "${_bin_dir}" USE_SOURCE_PERMISSIONS)
    configure_file("${_bin_dir}/${_app}" "${_bin_dir}/App_CycCoreTwin${CMAKE_EXECUTABLE_SUFFIX}" COPYONLY)
    # Stamp of the releases before v0.3.0, which held only the filter and were unpacked into bin/filters
    file(REMOVE "${_bin_dir}/${CyC_FILTERS_PATH}/.${_name}.release")
    file(WRITE "${_stamp}" "${_url}\n")
    file(REMOVE_RECURSE "${_unpack_dir}")
    message(STATUS "${_name}: release ${CyC_GRAPHSENSE_RELEASE} installed in ${_bin_dir}")
endfunction()

# CyberCortex.AI runtime, GraphSense Slam and the visualization filters: prebuilt
if (NOT ANDROID)
    cyc_release(CyC_GraphSense Filter_Vision_GraphSense)
endif ()

# Sensors (camera and IMU filters that feed GraphSense), when the CyC_Sensors submodule is checked out
if (EXISTS "${CMAKE_SOURCE_DIR}/CyC_Sensors/src/Filter_HW_RgbdCamera/CMakeLists.txt")
    add_subdirectory(CyC_Sensors/src/Robot_RealSense)
    add_cyc_filter(Filter_HW_RgbdCamera CyC_Sensors/src/Filter_HW_RgbdCamera)
    add_cyc_filter(Filter_HW_Imu CyC_Sensors/src/Filter_HW_Imu)
endif ()

# Slam baselines: competing algorithms wrapped as filters, for evaluation only (see src/baselines_common).
# Off by default (Build_Filter_Vision_<name>), Linux only. Their source is downloaded at configure time.
# ORB-SLAM3, OpenVINS and VINS-RGBD are GPLv3: never distribute these filter libraries.
if (UNIX AND NOT ANDROID)
    add_cyc_filter(Filter_Vision_OrbSlam3 src/Filter_Vision_OrbSlam3)
    add_cyc_filter(Filter_Vision_OpenVins src/Filter_Vision_OpenVins)
    add_cyc_filter(Filter_Vision_VinsRgbd src/Filter_Vision_VinsRgbd)
    add_cyc_filter(Filter_Vision_RtabMap src/Filter_Vision_RtabMap)
    add_cyc_filter(Filter_Vision_Okvis2 src/Filter_Vision_Okvis2)
endif ()

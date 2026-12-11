# ThreadSLAM

ThreadSLAM is a visual-inertial SLAM method from CyberCortex Robotics, based on RGB-D images and IMU data. It can also be run as a filter in the [CyberCortex.AI](https://github.com/cybercortex-robotics/CyC_inference) operating system.

ThreadSLAM tracks image points by optical flow. Each point keeps one identity, its *thread*, from a short-lived track to a point of the persistent map, so tracking the map needs no descriptor matching in every frame. The body state is estimated in a sliding-window factor graph, and the persistent keyframe map is used for relocalization and loop closure.

ThreadSLAM is the state estimation and mapping module of GraphSense, the CyberCortex Robotics sensing system, which also covers object detection, semantic segmentation and 3D environment modelling.

This repository holds:

- the build setup that downloads the prebuilt ThreadSLAM filter, the CyberCortex.AI runtime (`App_CycCore`) and the visualization filters from this repository's [GitHub releases](https://github.com/cybercortex-robotics/ThreadSlam/releases);
- the camera and IMU filters, built from source from the [CyC_Sensors](https://github.com/cybercortex-robotics/CyC_Sensors) submodule;
- the baseline SLAM / VIO methods used in the evaluation (ORB-SLAM3, OpenVINS, VINS-RGBD, RTAB-Map, OKVIS2), each wrapped as a CyberCortex.AI filter;
- the datablock configurations (`etc/datablocks`), the sensor calibrations (`etc/calibration`) and the evaluation scripts (`tools/eval`).

## Requirements

- Linux x86-64. The prebuilt binaries are made for **Ubuntu 22.04**. They only run on the distribution they were built on, and CMake downloads the release that matches your distribution.
- CMake 3.14 or newer, a C++17 compiler and `cmake-gui` (or `ccmake`).
- Git, to fetch the submodules and, when you build the baselines, their upstream sources.

## Getting the code

```bash
git clone --recursive https://github.com/cybercortex-robotics/ThreadSlam.git
cd ThreadSlam
```

If you cloned without `--recursive`, run this to get the submodules:

```bash
git submodule update --init --recursive
```

## Running the binaries

To run ThreadSLAM without building anything, download the standalone package from the [v0.3.0 release](https://github.com/cybercortex-robotics/ThreadSlam/releases/tag/v0.3.0). You don't need to clone this repository for it. The package holds `App_CycCore` and the ThreadSLAM, camera, IMU and visualization filters. It also holds the datablock `etc/datablocks/thread_slam.conf` and the calibrations and vocabulary it uses. It is built for Ubuntu 22.04 and runs only there.

The package unpacks into a folder named `ThreadSlam`, so unzip it outside your clone of this repository:

```bash
wget https://github.com/cybercortex-robotics/ThreadSlam/releases/download/v0.3.0/ThreadSlam-linux-gcc-x64-ubuntu22.04.zip
unzip ThreadSlam-linux-gcc-x64-ubuntu22.04.zip
cd ThreadSlam
```

Ceres and librealsense come with the package. The other libraries it needs are installed with apt, and `BUILD_INFO.txt` lists them at the end, under `apt packages needed at run time`. This command installs them:

```bash
sudo apt install $(sed '1,/^apt packages needed at run time:/d' BUILD_INFO.txt)
```

Download the test sequence into `data/`, as described in [Test sequence](#test-sequence). Then run this from the `ThreadSlam` folder:

```bash
./bin/App_CycCore etc/datablocks/thread_slam.conf
```

The options, the log and the parameters are the same as in [Running ThreadSLAM](#running-threadslam).

## Building

When you configure the project, CMake downloads the ThreadSLAM release and unpacks it into `bin/`. You get `App_CycCore` and its libraries, plus the ThreadSLAM and visualization filters in `bin/filters`. It does this once per release.

Next, choose which filters to build from source. ThreadSLAM needs an RGB-D camera filter and an IMU filter. Open the project in `cmake-gui` with `build/` as the build folder and press **Configure**. Then tick:

- `Build_Filter_HW_RgbdCamera`
- `Build_Filter_HW_Imu`

![Selecting the RGB-D camera and IMU filters in cmake-gui](doc/figs/cmake_gui.png)

Press **Configure** again, then **Generate**, and build:

```bash
cmake --build build -j4
```

The command-line equivalent is:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
      -DBuild_Filter_HW_RgbdCamera=TRUE -DBuild_Filter_HW_Imu=TRUE
cmake --build build -j4
```

The built filters are written to `bin/filters`, next to the prebuilt ones.

## Test sequence

A test sequence is published on Zenodo: [doi:10.5281/zenodo.24863045](https://zenodo.org/records/24863045). Download `sub_tampa_02_ir_tiny.zip` and unzip it into `data/`:

```bash
wget -O data/sub_tampa_02_ir_tiny.zip "https://zenodo.org/records/24863045/files/sub_tampa_02_ir_tiny.zip?download=1"
unzip data/sub_tampa_02_ir_tiny.zip -d data/
```

You should end up with the folder `data/sub_tampa_02_ir_tiny/`. `etc/datablocks/thread_slam.conf` already points to it (`ReplayDB`).

## Running ThreadSLAM

Run this from the repository root (the datablock's `BasePath` is `.`):

```bash
./bin/App_CycCore etc/datablocks/thread_slam.conf
```

The camera and IMU filters replay the test sequence and feed it to the ThreadSLAM filter. Its trajectory and map are shown in the visualization filters. Add `--no-viz` before the configuration file to run without the Qt plots. The log is written to `logs/thread_slam.log`.

The main ThreadSLAM parameters are in `etc/datablocks/thread_slam.conf`, under the `ThreadSlam` filter:

| Parameter      | Value in the example        | Meaning                                        |
|----------------|-----------------------------|------------------------------------------------|
| `slam_type`    | `rgbd_imu`                  | sensor setup (RGB-D and IMU)                   |
| `tracker`      | `orb`                       | feature tracker                                |
| `matcher`      | `bitwise`                   | feature matcher                                |
| `loop_closure` | `true`                      | turns loop closure on or off                   |
| `vocab`        | `etc/env/ORBvoc.bin`        | vocabulary used for loop closure               |
| `initial_pose` | `0, 0, 0, 0, 0, 0`          | starting pose (x, y, z, roll, pitch, yaw)      |

## Baselines

The baselines are optional. To build them, tick the matching options in `cmake-gui` (the highlighted block in the screenshot above):

| CMake option                   | Method    | Upstream                                                        | Version         |
|--------------------------------|-----------|-----------------------------------------------------------------|-----------------|
| `Build_Filter_Vision_OrbSlam3` | ORB-SLAM3 | [UZ-SLAMLab/ORB_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) | `v1.0-release`  |
| `Build_Filter_Vision_OpenVins` | OpenVINS  | [rpng/open_vins](https://github.com/rpng/open_vins)             | `v2.7`          |
| `Build_Filter_Vision_VinsRgbd` | VINS-RGBD | [STAR-Center/VINS-RGBD](https://github.com/STAR-Center/VINS-RGBD) | `7770d77`     |
| `Build_Filter_Vision_RtabMap`  | RTAB-Map  | [introlab/rtabmap](https://github.com/introlab/rtabmap)         | `0.24.2`        |
| `Build_Filter_Vision_Okvis2`   | OKVIS2    | [ethz-mrl/okvis2](https://github.com/ethz-mrl/okvis2)           | pinned commit   |

The upstream sources are not stored in this repository. CMake downloads each one at configure time, at the revision listed above, and builds it into the filter. Each baseline replaces the ThreadSLAM filter in a datablock of its own, keeping the same filter ID and output, so the camera, IMU and visualization filters work unchanged:

```bash
./bin/App_CycCore etc/datablocks/orbslam3.conf
./bin/App_CycCore etc/datablocks/openvins.conf
./bin/App_CycCore etc/datablocks/vinsrgbd.conf
./bin/App_CycCore etc/datablocks/rtabmap.conf
./bin/App_CycCore etc/datablocks/okvis2.conf
```

Before you run a baseline datablock, set its `ReplayDB` and the camera and IMU calibration paths to your sequence, as in `thread_slam.conf`.

The baselines are Linux only and are built for evaluation. ORB-SLAM3, OpenVINS and VINS-RGBD are licensed under GPLv3: a filter library built from them is covered by the GPL, so do not distribute it.

## Evaluation

`tools/eval/run_eval.py` replays a set of sequences with ThreadSLAM and each baseline, one run at a time, and writes the trajectories and timings to `logs/eval`. `tools/eval/check_eval.py` compares those trajectories with the ground truth and reports ATE, RPE, scale and coverage. Each method is named after its datablock in `etc/datablocks`: `ThreadSlam` (`thread_slam.conf`), `orbslam3`, `openvins`, `vinsrgbd`, `rtabmap` and `okvis2`. Pass these names to `--methods` to run or compare only some of them. Both scripts need Python 3 with `libconf`, `numpy` and `scipy`. Run either one with `--help` to see its options.

## Repository layout

```
bin/            runtime and filters (downloaded release + filters built here)
CyC_inference/  CyberCortex.AI inference engine (submodule; headers and CMake helpers)
CyC_Sensors/    camera and IMU filters (submodule)
data/           test sequences
doc/            figures
etc/            datablocks, calibrations, vocabulary, object classes
logs/           run logs and evaluation output
src/            baseline filters and their shared code (src/baselines_common)
tools/eval/     evaluation scripts
```

## Citation

If you use this work, please cite CyberCortex.AI:

```bibtex
@article{CyberCortex_AI,
  author  = {Grigorescu, Sorin and Zaha, Mihai},
  title   = {CyberCortex.AI: An AI-based operating system for autonomous robotics and complex automation},
  journal = {Journal of Field Robotics},
  volume  = {42},
  number  = {2},
  pages   = {474-492},
  doi     = {10.1002/rob.22426},
  year    = {2025}
}
```

If you use the test sequence, please also cite the dataset: CyberCortex Robotics, *Brasov: Outdoor Visual-Inertial Sequences of Brasov, Romania*, Zenodo, 2026, [doi:10.5281/zenodo.24863045](https://doi.org/10.5281/zenodo.24863045) (CC BY 4.0).

## Contact

Please open an issue, or contact us at [contact@cybercortex.ai](mailto:contact@cybercortex.ai).

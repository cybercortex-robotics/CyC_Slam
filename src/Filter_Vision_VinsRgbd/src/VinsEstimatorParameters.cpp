// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Replaces vins_estimator/src/parameters.cpp of VINS-RGBD, which reads the path of the configuration file from
// the ROS parameter server and creates its result files. The global variables are the ones declared in the
// estimator's own parameters.h; they are filled from the same YAML keys, with the same derived values.

#include "parameters.h"     // vins_estimator/src/parameters.h
#include "VinsEstimatorParameters.h"

double INIT_DEPTH;
double MIN_PARALLAX;
double ACC_N, ACC_W;
double GYR_N, GYR_W;

std::vector<Eigen::Matrix3d> RIC;
std::vector<Eigen::Vector3d> TIC;

Eigen::Vector3d G{0.0, 0.0, 9.8};

double BIAS_ACC_THRESHOLD;
double BIAS_GYR_THRESHOLD;
double SOLVER_TIME;
int NUM_ITERATIONS;
int ESTIMATE_EXTRINSIC;
int ESTIMATE_TD;
int ROLLING_SHUTTER;
std::string EX_CALIB_RESULT_PATH;
std::string VINS_RESULT_PATH;
double ROW, COL;
double TD, TR;

namespace cyc_vins
{
    bool load_estimator_parameters(const std::string& _config_file, std::string& _out_error)
    {
        cv::FileStorage fsSettings(_config_file, cv::FileStorage::READ);
        if (!fsSettings.isOpened())
        {
            _out_error = "cannot open the VINS-RGBD configuration file '" + _config_file + "'";
            return false;
        }

        SOLVER_TIME = fsSettings["max_solver_time"];
        NUM_ITERATIONS = fsSettings["max_num_iterations"];
        MIN_PARALLAX = fsSettings["keyframe_parallax"];
        MIN_PARALLAX = MIN_PARALLAX / FOCAL_LENGTH;

        std::string OUTPUT_PATH;
        fsSettings["output_path"] >> OUTPUT_PATH;
        VINS_RESULT_PATH = OUTPUT_PATH + "/vins_result_no_loop.csv";
        EX_CALIB_RESULT_PATH = OUTPUT_PATH + "/extrinsic_parameter.csv";

        ACC_N = fsSettings["acc_n"];
        ACC_W = fsSettings["acc_w"];
        GYR_N = fsSettings["gyr_n"];
        GYR_W = fsSettings["gyr_w"];
        G.z() = fsSettings["g_norm"];
        ROW = fsSettings["image_height"];
        COL = fsSettings["image_width"];

        RIC.clear();
        TIC.clear();
        ESTIMATE_EXTRINSIC = fsSettings["estimate_extrinsic"];
        if (ESTIMATE_EXTRINSIC == 2)
        {
            RIC.push_back(Eigen::Matrix3d::Identity());
            TIC.push_back(Eigen::Vector3d::Zero());
        }
        else
        {
            cv::Mat cv_R, cv_T;
            fsSettings["extrinsicRotation"] >> cv_R;
            fsSettings["extrinsicTranslation"] >> cv_T;
            if (cv_R.empty() || cv_T.empty())
            {
                _out_error = "extrinsicRotation / extrinsicTranslation missing in '" + _config_file + "'";
                return false;
            }
            Eigen::Matrix3d eigen_R;
            Eigen::Vector3d eigen_T;
            cv::cv2eigen(cv_R, eigen_R);
            cv::cv2eigen(cv_T, eigen_T);
            Eigen::Quaterniond Q(eigen_R);
            eigen_R = Q.normalized();
            RIC.push_back(eigen_R);
            TIC.push_back(eigen_T);
        }

        INIT_DEPTH = 5.0;
        BIAS_ACC_THRESHOLD = 0.1;
        BIAS_GYR_THRESHOLD = 0.1;

        TD = fsSettings["td"];
        ESTIMATE_TD = fsSettings["estimate_td"];

        ROLLING_SHUTTER = fsSettings["rolling_shutter"];
        if (ROLLING_SHUTTER)
            TR = fsSettings["rolling_shutter_tr"];
        else
            TR = 0;

        fsSettings.release();
        return true;
    }
}

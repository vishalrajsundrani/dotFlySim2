/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 * 
 * This file is part of VINS.
 * 
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *******************************************************/

#include "parameters.h"

#include <filesystem>
#include <stdexcept>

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
std::string OUTPUT_FOLDER;
std::string IMU_TOPIC;
int ROW, COL;
double TD;
int NUM_OF_CAM;
int STEREO;
int USE_IMU;
int MULTIPLE_THREAD;
map<int, Eigen::Vector3d> pts_gt;
std::string IMAGE0_TOPIC, IMAGE1_TOPIC;
std::string FISHEYE_MASK;
std::vector<std::string> CAM_NAMES;
int MAX_CNT;
int MIN_DIST;
double F_THRESHOLD;
int SHOW_TRACK;
int FLOW_BACK;


void readParameters(std::string config_file)
{
    FILE *fh = fopen(config_file.c_str(),"r");
    if(fh == NULL){
        ROS_ERROR("config_file doesn't exist; wrong config_file path: %s", config_file.c_str());
        throw std::runtime_error("config_file not found: " + config_file);
    }
    fclose(fh);

    cv::FileStorage fsSettings(config_file, cv::FileStorage::READ);
    if(!fsSettings.isOpened())
    {
        ROS_ERROR("failed to open config_file: %s", config_file.c_str());
        throw std::runtime_error("failed to open config_file: " + config_file);
    }

    fsSettings["image0_topic"] >> IMAGE0_TOPIC;
    fsSettings["image1_topic"] >> IMAGE1_TOPIC;
    MAX_CNT = fsSettings["max_cnt"];
    MIN_DIST = fsSettings["min_dist"];
    F_THRESHOLD = fsSettings["F_threshold"];
    SHOW_TRACK = fsSettings["show_track"];
    FLOW_BACK = fsSettings["flow_back"];

    MULTIPLE_THREAD = fsSettings["multiple_thread"];

    USE_IMU = fsSettings["imu"];
    ROS_INFO("USE_IMU: %d", USE_IMU);
    if(USE_IMU)
    {
        fsSettings["imu_topic"] >> IMU_TOPIC;
        ROS_INFO("IMU_TOPIC: %s", IMU_TOPIC.c_str());
        ACC_N = fsSettings["acc_n"];
        ACC_W = fsSettings["acc_w"];
        GYR_N = fsSettings["gyr_n"];
        GYR_W = fsSettings["gyr_w"];
        G.z() = fsSettings["g_norm"];
    }

    SOLVER_TIME = fsSettings["max_solver_time"];
    NUM_ITERATIONS = fsSettings["max_num_iterations"];
    MIN_PARALLAX = fsSettings["keyframe_parallax"];
    MIN_PARALLAX = MIN_PARALLAX / FOCAL_LENGTH;

    fsSettings["output_path"] >> OUTPUT_FOLDER;
    if (!OUTPUT_FOLDER.empty())
    {
        while (OUTPUT_FOLDER.size() > 1 && OUTPUT_FOLDER.back() == '/')
            OUTPUT_FOLDER.pop_back();
        std::error_code ec;
        std::filesystem::create_directories(OUTPUT_FOLDER, ec);
        if (ec)
            ROS_ERROR("could not create output directory '%s': %s",
                      OUTPUT_FOLDER.c_str(), ec.message().c_str());
    }
    VINS_RESULT_PATH = OUTPUT_FOLDER + "/vio.csv";
    ROS_INFO("result path: %s", VINS_RESULT_PATH.c_str());
    std::ofstream fout(VINS_RESULT_PATH, std::ios::out);
    if (!fout.is_open())
        ROS_ERROR("could not open result file for writing: %s", VINS_RESULT_PATH.c_str());
    fout.close();

    ESTIMATE_EXTRINSIC = fsSettings["estimate_extrinsic"];
    if (ESTIMATE_EXTRINSIC == 2)
    {
        ROS_INFO("no prior extrinsic parameter; calibrating online");
        RIC.push_back(Eigen::Matrix3d::Identity());
        TIC.push_back(Eigen::Vector3d::Zero());
        EX_CALIB_RESULT_PATH = OUTPUT_FOLDER + "/extrinsic_parameter.csv";
    }
    else 
    {
        if ( ESTIMATE_EXTRINSIC == 1)
        {
            ROS_INFO("optimizing extrinsic parameter around the initial guess");
            EX_CALIB_RESULT_PATH = OUTPUT_FOLDER + "/extrinsic_parameter.csv";
        }
        if (ESTIMATE_EXTRINSIC == 0)
            ROS_INFO("fixing extrinsic parameter");

        cv::Mat cv_T;
        fsSettings["body_T_cam0"] >> cv_T;
        Eigen::Matrix4d T;
        cv::cv2eigen(cv_T, T);
        RIC.push_back(T.block<3, 3>(0, 0));
        TIC.push_back(T.block<3, 1>(0, 3));
    } 
    
    NUM_OF_CAM = fsSettings["num_of_cam"];
    ROS_INFO("camera number: %d", NUM_OF_CAM);

    if(NUM_OF_CAM != 1 && NUM_OF_CAM != 2)
    {
        ROS_ERROR("num_of_cam must be 1 or 2, got %d", NUM_OF_CAM);
        throw std::runtime_error("invalid num_of_cam in config_file");
    }


    int pn = config_file.find_last_of('/');
    std::string configPath = config_file.substr(0, pn);
    
    std::string cam0Calib;
    fsSettings["cam0_calib"] >> cam0Calib;
    std::string cam0Path = configPath + "/" + cam0Calib;
    CAM_NAMES.push_back(cam0Path);

    if(NUM_OF_CAM == 2)
    {
        STEREO = 1;
        std::string cam1Calib;
        fsSettings["cam1_calib"] >> cam1Calib;
        std::string cam1Path = configPath + "/" + cam1Calib; 
        //printf("%s cam1 path\n", cam1Path.c_str() );
        CAM_NAMES.push_back(cam1Path);
        
        cv::Mat cv_T;
        fsSettings["body_T_cam1"] >> cv_T;
        Eigen::Matrix4d T;
        cv::cv2eigen(cv_T, T);
        RIC.push_back(T.block<3, 3>(0, 0));
        TIC.push_back(T.block<3, 1>(0, 3));
    }

    if (IMAGE0_TOPIC.empty())
    {
        ROS_ERROR("image0_topic is missing from config_file: %s", config_file.c_str());
        throw std::runtime_error("missing image0_topic in config_file");
    }
    if (STEREO && IMAGE1_TOPIC.empty())
    {
        ROS_ERROR("image1_topic is missing but num_of_cam is 2");
        throw std::runtime_error("missing image1_topic in config_file");
    }
    if (USE_IMU && IMU_TOPIC.empty())
    {
        ROS_ERROR("imu_topic is missing but imu is enabled");
        throw std::runtime_error("missing imu_topic in config_file");
    }

    for (const auto &cam_name : CAM_NAMES)
    {
        FILE *cam_fh = fopen(cam_name.c_str(), "r");
        if (cam_fh == nullptr)
        {
            ROS_ERROR("camera calibration file not found: %s", cam_name.c_str());
            throw std::runtime_error("missing camera calibration file: " + cam_name);
        }
        fclose(cam_fh);
        ROS_INFO("camera calibration file: %s", cam_name.c_str());
    }

    ROS_INFO("input topics: image0='%s' image1='%s' imu='%s'",
             IMAGE0_TOPIC.c_str(), IMAGE1_TOPIC.c_str(), IMU_TOPIC.c_str());

    INIT_DEPTH = 5.0;
    BIAS_ACC_THRESHOLD = 0.1;
    BIAS_GYR_THRESHOLD = 0.1;

    TD = fsSettings["td"];
    ESTIMATE_TD = fsSettings["estimate_td"];
    if (ESTIMATE_TD)
        ROS_INFO_STREAM("Unsynchronized sensors, online estimate time offset, initial td: " << TD);
    else
        ROS_INFO_STREAM("Synchronized sensors, fix time offset: " << TD);

    ROW = fsSettings["image_height"];
    COL = fsSettings["image_width"];
    ROS_INFO("image size: %d x %d (COL x ROW)", COL, ROW);
    if (ROW <= 0 || COL <= 0)
    {
        ROS_ERROR("invalid image_width/image_height in config_file: %d x %d", COL, ROW);
        throw std::runtime_error("invalid image dimensions in config_file");
    }

    if(!USE_IMU)
    {
        ESTIMATE_EXTRINSIC = 0;
        ESTIMATE_TD = 0;
        ROS_INFO("no IMU: fixing extrinsic parameter and disabling time-offset calibration");
    }

    fsSettings.release();
}

/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 *
 * This file is part of VINS.
 *
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *******************************************************/

#include "parameters.h"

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
double FLOW_BACK_THRESHOLD;

// Dynamic detection parameters
int ENABLE_DYNAMIC_DETECTION;
double DYNAMIC_DSS_THRESHOLD_FRONTEND;
double DYNAMIC_W_FLOW;
double DYNAMIC_W_EPOPOLAR;


// Metric-specific thresholds (sigmoid parameters removed - no longer used)
double DYNAMIC_T_FLOW_DIFF_SQ;
double DYNAMIC_T_EPIPOLAR_RES_SQ;

double DYNAMIC_MIN_PERCENT_INCONSISTENT_OBS_FOR_TRACK;

// 废弃参数已清理 (2025-01-18)

// Event-Triggered Dynamic Filtering - Phase 1: Simplified Trigger Mechanism
bool TRIGGER_ENABLED = true;                     // 触发机制总开关
double TRACKING_RATE_THRESHOLD = 0.7;            // 光流追踪成功率阈值（默认值，会被配置文件覆盖）
int TRIGGER_K_ON_FRAMES = 1;                     // 触发平滑帧数（快速进入）
int TRIGGER_K_OFF_FRAMES = 10;                   // 取消触发平滑帧数（保守退出）

// DG-RANSAC Parameters - Module 2
bool ENABLE_DG_RANSAC = true;                    // DG-RANSAC总开关
double DG_RANSAC_DEPTH_NOISE_SIGMA = 0.15;       // 深度噪声标准差
double DG_RANSAC_CONF_MIN_THRESHOLD = 0.3;       // 最低置信度阈值
double DG_RANSAC_CONF_HIGH_THRESHOLD = 0.7;      // 高置信度阈值
double DG_RANSAC_CONF_SIGMA_RATE = 0.5;          // 深度变化率标准差 (m/s)
double DG_RANSAC_CONF_SIGMA_RELATIVE = 0.05;     // 相对变化标准差 (5%)
int DG_RANSAC_LOCAL_WINDOW_SIZE = 9;             // 局部滤波窗口大小 (9x9) - 减小以提高性能
int DG_RANSAC_FILTER_KERNEL = 5;                 // 中值滤波核大小 (5x5) - 减小滤波核
double DG_RANSAC_HIGH_CONF_FILTER_THRESHOLD = 0.5; // 高置信度筛选阈值
int DG_RANSAC_MIN_POINTS = 8;                    // RANSAC最少点数
bool DG_RANSAC_FALLBACK_ENABLED = true;          // 启用回退到传统RANSAC
double DG_RANSAC_EPIPOLAR_THRESHOLD = 1.0;       // 对极误差阈值（像素）
double DG_RANSAC_DEPTH_ERROR_THRESHOLD = 0.2;    // 深度误差阈值（归一化）
int DG_RANSAC_MIN_ITERATIONS = 50;               // 最小迭代次数
int DG_RANSAC_MAX_ITERATIONS = 300;              // 最大迭代次数
bool DG_RANSAC_ADAPTIVE_ITERATIONS = true;       // 启用自适应迭代
double DG_RANSAC_EARLY_TERMINATION_RATIO = 0.8;  // 提前终止内点比例

// Logging Configuration
bool ENABLE_DETAILED_LOG = false;                // 启用详细调试日志
int LOG_INTERVAL = 100;                          // 统计日志输出间隔（帧）
bool LOG_TRIGGER_EVENTS = true;                  // 记录触发状态切换
bool LOG_STATISTICS = true;                      // 记录统计信息
bool LOG_PERFORMANCE = true;                     // 记录性能计时
bool LOG_DEPTH_PREPROCESS = false;               // 记录深度预处理详情
bool LOG_CONFIDENCE_COMPUTE = false;             // 记录置信度计算详情
bool LOG_RANSAC_DETAILS = false;                 // 记录RANSAC详细信息
bool LOG_DEPTH_MOTION = false;                   // 记录深度运动验证详情

// Phase 2: Suspicious Point Expansion Parameters
double BASE_EXPAND_RADIUS = 50.0;
double DENSE_EXPAND_RADIUS = 100.0;
int OUTLIER_DENSITY_THRESHOLD = 3;
double MAX_SUSPICIOUS_RATIO = 0.5;

// Phase 3: 深度图处理参数
std::string DEPTH_TOPIC;
double DEPTH_MIN_RANGE = 0.1;  // 放宽最小范围，D435i在0.1-0.3m也有部分有效数据
double DEPTH_MAX_RANGE = 8.0;  // 增大最大范围，与配置文件保持一致

// Phase 3: 深度变化率验证参数
int MIN_DEPTH_SAMPLES = 2;
double DEPTH_RATE_TOLERANCE_SIGMA = 3.0;
double DEPTH_NOISE_STD = 0.02;

// Phase 3: IMU速度全局变量（线程安全）
Eigen::Vector3d LATEST_CAMERA_VELOCITY = Eigen::Vector3d::Zero();
Eigen::Vector3d LATEST_CAMERA_ANGULAR_VELOCITY = Eigen::Vector3d::Zero();
Eigen::Matrix3d LATEST_CAMERA_ROTATION = Eigen::Matrix3d::Identity();
bool HAS_VALID_CAMERA_VELOCITY = false;
std::mutex VELOCITY_MUTEX;

// Module Control Switches
bool ENABLE_PRE_FILTERING = false;           // 前置流程：默认关闭（暂未完全实现）

// Depth Confidence Computation Parameters
double DEPTH_CONFIDENCE_SIGMA_RELATIVE = 0.08;  // 相对变化标准差（8%）- 放宽以适应D435i噪声
double DEPTH_CONFIDENCE_SIGMA_RATE = 0.5;       // 深度变化率标准差 (m/s) - 放宽以适应相机运动
double DEPTH_CONFIDENCE_MIN_THRESHOLD = 0.3;    // 最低置信度阈值
double DEPTH_CONFIDENCE_HIGH_THRESHOLD = 0.7;   // 高置信度阈值
int DEPTH_FILTER_SIZE = 5;                      // 深度滤波窗口大小

// Module 3: Post-Verification Parameters
bool ENABLE_POST_VERIFICATION = false;          // Module 3开关（默认关闭）
double POST_VERIFY_SUSPICIOUS_THRESHOLD = 0.5;  // 可疑内点置信度阈值
int POST_VERIFY_MAX_COUNT = 20;                 // 最大验证数量

// Temporary compatibility parameters (to avoid compilation errors)
double FRONTEND_DYNAMIC_RATIO_THRESHOLD = 0.15;
double FRONTEND_RESET_RATIO_THRESHOLD = 0.05;
int FRONTEND_DYNAMIC_DEBUG_LEVEL = 1;

template <typename T>
T readParam(ros::NodeHandle &n, std::string name)
{
    T ans;
    if (n.getParam(name, ans))
    {
        ROS_INFO_STREAM("Loaded " << name << ": " << ans);
    }
    else
    {
        ROS_ERROR_STREAM("Failed to load " << name);
        n.shutdown();
    }
    return ans;
}

void readParameters(std::string config_file)
{
    FILE *fh = fopen(config_file.c_str(),"r");
    if(fh == NULL){
        ROS_WARN("config_file dosen't exist; wrong config_file path");
        ROS_BREAK();
        return;
    }
    fclose(fh);

    cv::FileStorage fsSettings(config_file, cv::FileStorage::READ);
    if(!fsSettings.isOpened())
    {
        std::cerr << "ERROR: Wrong path to settings" << std::endl;
    }

    fsSettings["image0_topic"] >> IMAGE0_TOPIC;
    fsSettings["image1_topic"] >> IMAGE1_TOPIC;
    MAX_CNT = fsSettings["max_cnt"];
    MIN_DIST = fsSettings["min_dist"];
    F_THRESHOLD = fsSettings["F_threshold"];
    SHOW_TRACK = fsSettings["show_track"];
    FLOW_BACK = fsSettings["flow_back"];
    
    // Load flow_back_threshold with default value
    cv::FileNode fb_thresh_node = fsSettings["flow_back_threshold"];
    if (fb_thresh_node.empty()) {
        FLOW_BACK_THRESHOLD = 1.5;  // Default to 1.5 pixels
        ROS_WARN("flow_back_threshold not found, using default: 1.5");
    } else {
        fb_thresh_node >> FLOW_BACK_THRESHOLD;
    }
    ROS_INFO_STREAM("Loaded flow_back_threshold: " << FLOW_BACK_THRESHOLD);

    MULTIPLE_THREAD = fsSettings["multiple_thread"];

    USE_IMU = fsSettings["imu"];
    printf("USE_IMU: %d\n", USE_IMU);
    if(USE_IMU)
    {
        fsSettings["imu_topic"] >> IMU_TOPIC;
        printf("IMU_TOPIC: %s\n", IMU_TOPIC.c_str());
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
    VINS_RESULT_PATH = OUTPUT_FOLDER + "/vio.csv";
    std::cout << "result path " << VINS_RESULT_PATH << std::endl;
    std::ofstream fout(VINS_RESULT_PATH, std::ios::out);
    fout.close();

    ESTIMATE_EXTRINSIC = fsSettings["estimate_extrinsic"];
    if (ESTIMATE_EXTRINSIC == 2)
    {
        ROS_WARN("have no prior about extrinsic param, calibrate extrinsic param");
        RIC.push_back(Eigen::Matrix3d::Identity());
        TIC.push_back(Eigen::Vector3d::Zero());
        EX_CALIB_RESULT_PATH = OUTPUT_FOLDER + "/extrinsic_parameter.csv";
    }
    else
    {
        if ( ESTIMATE_EXTRINSIC == 1)
        {
            ROS_WARN(" Optimize extrinsic param around initial guess!");
            EX_CALIB_RESULT_PATH = OUTPUT_FOLDER + "/extrinsic_parameter.csv";
        }
        if (ESTIMATE_EXTRINSIC == 0)
            ROS_WARN(" fix extrinsic param ");

        cv::Mat cv_T;
        fsSettings["body_T_cam0"] >> cv_T;
        Eigen::Matrix4d T;
        cv::cv2eigen(cv_T, T);
        RIC.push_back(T.block<3, 3>(0, 0));
        TIC.push_back(T.block<3, 1>(0, 3));
    }

    NUM_OF_CAM = fsSettings["num_of_cam"];
    printf("camera number %d\n", NUM_OF_CAM);

    if(NUM_OF_CAM != 1 && NUM_OF_CAM != 2)
    {
        printf("num_of_cam should be 1 or 2\n");
        assert(0);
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
    ROS_INFO("ROW: %d COL: %d ", ROW, COL);

    // 废弃参数已清理 (2025-01-18)

    // Event-Triggered Dynamic Filtering - Phase 1: Simplified Trigger Mechanism
    cv::FileNode trigger_node = fsSettings["dynamic_trigger"];
    if (!trigger_node.empty()) {
        int enabled = 1;
        trigger_node["enabled"] >> enabled;
        TRIGGER_ENABLED = (enabled != 0);
        trigger_node["tracking_rate_threshold"] >> TRACKING_RATE_THRESHOLD;
        trigger_node["k_on_frames"] >> TRIGGER_K_ON_FRAMES;
        trigger_node["k_off_frames"] >> TRIGGER_K_OFF_FRAMES;
        
        ROS_INFO("[DynamicTrigger] Enabled: %s", TRIGGER_ENABLED ? "YES" : "NO");
        if (TRIGGER_ENABLED) {
            ROS_INFO("[DynamicTrigger] tracking_rate_threshold=%.2f, k_on=%d, k_off=%d",
                     TRACKING_RATE_THRESHOLD, TRIGGER_K_ON_FRAMES, TRIGGER_K_OFF_FRAMES);
        }
    } else {
        ROS_WARN("[DynamicTrigger] 'dynamic_trigger' section not found, using defaults");
        ROS_INFO("[DynamicTrigger] Defaults: enabled=%s, threshold=%.2f, k_on=%d, k_off=%d",
                 TRIGGER_ENABLED ? "YES" : "NO", TRACKING_RATE_THRESHOLD, TRIGGER_K_ON_FRAMES, TRIGGER_K_OFF_FRAMES);
    }
    
    // DG-RANSAC Parameters - Module 2
    cv::FileNode dg_ransac_node = fsSettings["dg_ransac"];
    if (!dg_ransac_node.empty()) {
        // 基础参数
        dg_ransac_node["local_window_size"] >> DG_RANSAC_LOCAL_WINDOW_SIZE;
        dg_ransac_node["filter_kernel"] >> DG_RANSAC_FILTER_KERNEL;
        dg_ransac_node["high_conf_filter_threshold"] >> DG_RANSAC_HIGH_CONF_FILTER_THRESHOLD;
        dg_ransac_node["min_points_for_ransac"] >> DG_RANSAC_MIN_POINTS;
        
        // 读取fallback_enabled
        cv::FileNode fallback_node = dg_ransac_node["fallback_enabled"];
        if (!fallback_node.empty()) {
            int fallback_val = 1;
            fallback_node >> fallback_val;
            DG_RANSAC_FALLBACK_ENABLED = (fallback_val != 0);
        }
        
        // RANSAC执行参数
        dg_ransac_node["epipolar_threshold"] >> DG_RANSAC_EPIPOLAR_THRESHOLD;
        dg_ransac_node["depth_error_threshold"] >> DG_RANSAC_DEPTH_ERROR_THRESHOLD;
        dg_ransac_node["min_iterations"] >> DG_RANSAC_MIN_ITERATIONS;
        dg_ransac_node["max_iterations"] >> DG_RANSAC_MAX_ITERATIONS;
        
        cv::FileNode adaptive_node = dg_ransac_node["adaptive_iterations"];
        if (!adaptive_node.empty()) {
            int adaptive_val = 1;
            adaptive_node >> adaptive_val;
            DG_RANSAC_ADAPTIVE_ITERATIONS = (adaptive_val != 0);
        }
        
        dg_ransac_node["early_termination_ratio"] >> DG_RANSAC_EARLY_TERMINATION_RATIO;
        
        ROS_INFO("[DG-RANSAC] Loaded parameters:");
        ROS_INFO("[DG-RANSAC]   Preprocessing: window=%dx%d, kernel=%dx%d",
                 DG_RANSAC_LOCAL_WINDOW_SIZE, DG_RANSAC_LOCAL_WINDOW_SIZE,
                 DG_RANSAC_FILTER_KERNEL, DG_RANSAC_FILTER_KERNEL);
        ROS_INFO("[DG-RANSAC]   Pre-filtering: high_conf_threshold=%.2f, min_points=%d, fallback=%s",
                 DG_RANSAC_HIGH_CONF_FILTER_THRESHOLD, DG_RANSAC_MIN_POINTS,
                 DG_RANSAC_FALLBACK_ENABLED ? "YES" : "NO");
        ROS_INFO("[DG-RANSAC]   RANSAC: epipolar_thresh=%.1f, depth_error_thresh=%.2f",
                 DG_RANSAC_EPIPOLAR_THRESHOLD, DG_RANSAC_DEPTH_ERROR_THRESHOLD);
        ROS_INFO("[DG-RANSAC]   Iterations: min=%d, max=%d, adaptive=%s, early_term=%.2f",
                 DG_RANSAC_MIN_ITERATIONS, DG_RANSAC_MAX_ITERATIONS,
                 DG_RANSAC_ADAPTIVE_ITERATIONS ? "YES" : "NO",
                 DG_RANSAC_EARLY_TERMINATION_RATIO);
    } else {
        ROS_WARN("[DG-RANSAC] 'dg_ransac' section not found, using defaults");
    }
    
    // Logging Configuration
    cv::FileNode logging_node = fsSettings["logging"];
    if (!logging_node.empty()) {
        cv::FileNode detailed_log_node = logging_node["enable_detailed_log"];
        if (!detailed_log_node.empty()) {
            int detailed_val = 0;
            detailed_log_node >> detailed_val;
            ENABLE_DETAILED_LOG = (detailed_val != 0);
        }
        
        logging_node["log_interval"] >> LOG_INTERVAL;
        
        cv::FileNode trigger_log_node = logging_node["log_trigger_events"];
        if (!trigger_log_node.empty()) {
            int trigger_val = 1;
            trigger_log_node >> trigger_val;
            LOG_TRIGGER_EVENTS = (trigger_val != 0);
        }
        
        cv::FileNode stats_log_node = logging_node["log_statistics"];
        if (!stats_log_node.empty()) {
            int stats_val = 1;
            stats_log_node >> stats_val;
            LOG_STATISTICS = (stats_val != 0);
        }
        
        cv::FileNode perf_log_node = logging_node["log_performance"];
        if (!perf_log_node.empty()) {
            int perf_val = 1;
            perf_log_node >> perf_val;
            LOG_PERFORMANCE = (perf_val != 0);
        }
        
        cv::FileNode depth_prep_log_node = logging_node["log_depth_preprocess"];
        if (!depth_prep_log_node.empty()) {
            int depth_prep_val = 0;
            depth_prep_log_node >> depth_prep_val;
            LOG_DEPTH_PREPROCESS = (depth_prep_val != 0);
        }
        
        cv::FileNode conf_log_node = logging_node["log_confidence_compute"];
        if (!conf_log_node.empty()) {
            int conf_val = 0;
            conf_log_node >> conf_val;
            LOG_CONFIDENCE_COMPUTE = (conf_val != 0);
        }
        
        cv::FileNode ransac_log_node = logging_node["log_ransac_details"];
        if (!ransac_log_node.empty()) {
            int ransac_val = 0;
            ransac_log_node >> ransac_val;
            LOG_RANSAC_DETAILS = (ransac_val != 0);
        }
        
        cv::FileNode motion_log_node = logging_node["log_depth_motion"];
        if (!motion_log_node.empty()) {
            int motion_val = 0;
            motion_log_node >> motion_val;
            LOG_DEPTH_MOTION = (motion_val != 0);
        }
        
        ROS_INFO("[Logging] Configuration loaded:");
        ROS_INFO("[Logging]   detailed_log=%s, interval=%d",
                 ENABLE_DETAILED_LOG ? "ON" : "OFF", LOG_INTERVAL);
        ROS_INFO("[Logging]   trigger=%s, stats=%s, perf=%s",
                 LOG_TRIGGER_EVENTS ? "ON" : "OFF",
                 LOG_STATISTICS ? "ON" : "OFF",
                 LOG_PERFORMANCE ? "ON" : "OFF");
        ROS_INFO("[Logging]   depth_prep=%s, confidence=%s, ransac=%s, motion=%s",
                 LOG_DEPTH_PREPROCESS ? "ON" : "OFF",
                 LOG_CONFIDENCE_COMPUTE ? "ON" : "OFF",
                 LOG_RANSAC_DETAILS ? "ON" : "OFF",
                 LOG_DEPTH_MOTION ? "ON" : "OFF");
    } else {
        ROS_WARN("[Logging] 'logging' section not found, using defaults");
        ROS_INFO("[Logging] Defaults: trigger=%s, stats=%s, perf=%s",
                 LOG_TRIGGER_EVENTS ? "ON" : "OFF",
                 LOG_STATISTICS ? "ON" : "OFF",
                 LOG_PERFORMANCE ? "ON" : "OFF");
    }
    
    // Depth Confidence Parameters
    cv::FileNode depth_conf_node = fsSettings["depth_confidence"];
    if (!depth_conf_node.empty()) {
        depth_conf_node["sigma_relative"] >> DEPTH_CONFIDENCE_SIGMA_RELATIVE;
        depth_conf_node["sigma_rate"] >> DEPTH_CONFIDENCE_SIGMA_RATE;
        depth_conf_node["min_threshold"] >> DEPTH_CONFIDENCE_MIN_THRESHOLD;
        depth_conf_node["high_threshold"] >> DEPTH_CONFIDENCE_HIGH_THRESHOLD;
        depth_conf_node["filter_size"] >> DEPTH_FILTER_SIZE;
        
        ROS_INFO("[DepthConfidence] Loaded parameters:");
        ROS_INFO("[DepthConfidence]   sigma_rate=%.2f m/s, sigma_relative=%.3f",
                 DEPTH_CONFIDENCE_SIGMA_RATE, DEPTH_CONFIDENCE_SIGMA_RELATIVE);
        ROS_INFO("[DepthConfidence]   thresholds: min=%.2f, high=%.2f, filter_size=%d",
                 DEPTH_CONFIDENCE_MIN_THRESHOLD, DEPTH_CONFIDENCE_HIGH_THRESHOLD, DEPTH_FILTER_SIZE);
    } else {
        ROS_WARN("[DepthConfidence] 'depth_confidence' section not found, using defaults");
        ROS_INFO("[DepthConfidence] Defaults: sigma_rate=%.2f, sigma_relative=%.3f, thresholds=[%.2f, %.2f]",
                 DEPTH_CONFIDENCE_SIGMA_RATE, DEPTH_CONFIDENCE_SIGMA_RELATIVE,
                 DEPTH_CONFIDENCE_MIN_THRESHOLD, DEPTH_CONFIDENCE_HIGH_THRESHOLD);
    }
    
    // Module 3: Post-Verification Parameters
    cv::FileNode post_verify_node = fsSettings["post_verification"];
    if (!post_verify_node.empty()) {
        int enabled;
        post_verify_node["enabled"] >> enabled;
        ENABLE_POST_VERIFICATION = (enabled != 0);
        post_verify_node["suspicious_threshold"] >> POST_VERIFY_SUSPICIOUS_THRESHOLD;
        post_verify_node["max_verify_count"] >> POST_VERIFY_MAX_COUNT;
        
        ROS_INFO("[PostVerification] Loaded parameters:");
        ROS_INFO("[PostVerification]   enabled=%s, suspicious_threshold=%.2f, max_count=%d",
                 ENABLE_POST_VERIFICATION ? "YES" : "NO",
                 POST_VERIFY_SUSPICIOUS_THRESHOLD, POST_VERIFY_MAX_COUNT);
    } else {
        ROS_INFO("[PostVerification] 'post_verification' section not found, using defaults (disabled)");
    }
    
    // Phase 2参数已废弃 (2025-01-18)

    // Phase 3: 读取深度图参数
    cv::FileNode depth_topic_node = fsSettings["depth0_topic"];
    if(!depth_topic_node.empty()) {
        depth_topic_node >> DEPTH_TOPIC;
        ROS_INFO("Depth topic: %s", DEPTH_TOPIC.c_str());
    } else {
        DEPTH_TOPIC = "";
    }

    // 深度范围参数在depth_verification节点下
    cv::FileNode depth_verification_node = fsSettings["depth_verification"];
    if(!depth_verification_node.empty()) {
        cv::FileNode depth_min_node = depth_verification_node["depth_min_range"];
        if(!depth_min_node.empty()) {
            depth_min_node >> DEPTH_MIN_RANGE;
            ROS_INFO("Read depth_min_range from config: %.1f", DEPTH_MIN_RANGE);
        }
        
        cv::FileNode depth_max_node = depth_verification_node["depth_max_range"];
        if(!depth_max_node.empty()) {
            depth_max_node >> DEPTH_MAX_RANGE;
            ROS_INFO("Read depth_max_range from config: %.1f", DEPTH_MAX_RANGE);
        }
    } else {
        ROS_WARN("depth_verification node not found in config, using defaults");
        DEPTH_MIN_RANGE = 0.3;
        DEPTH_MAX_RANGE = 5.0;
    }

    if(!DEPTH_TOPIC.empty()) {
        ROS_INFO_STREAM("Depth range: [" << DEPTH_MIN_RANGE << "m, " << DEPTH_MAX_RANGE << "m]");
    }

    // Phase 3参数已废弃 (2025-01-18)

    // Module Control Switches
    cv::FileNode module_control_node = fsSettings["module_control"];
    if (!module_control_node.empty() && module_control_node.isMap()) {
        int enable_pre = 0, enable_post = 1;  // 默认值
        module_control_node["enable_pre_filtering"] >> enable_pre;
        module_control_node["enable_post_verification"] >> enable_post;
        ENABLE_PRE_FILTERING = (enable_pre != 0);
        ENABLE_POST_VERIFICATION = (enable_post != 0);
        
        ROS_INFO("[ModuleControl] Pre-filtering: %s, Post-verification: %s",
                 ENABLE_PRE_FILTERING ? "ENABLED" : "DISABLED",
                 ENABLE_POST_VERIFICATION ? "ENABLED" : "DISABLED");
    } else {
        ROS_WARN("[ModuleControl] module_control not found in config, using defaults (pre=OFF, post=ON)");
    }

    // End of Event-Triggered Dynamic Filtering Parameter Loading




    // 废弃参数已清理 (2025-01-18)

    if(!USE_IMU)
    {
        ESTIMATE_EXTRINSIC = 0;
        ESTIMATE_TD = 0;
        printf("no imu, fix extrinsic param; no time offset calibration\n");
    }

    fsSettings.release();
}

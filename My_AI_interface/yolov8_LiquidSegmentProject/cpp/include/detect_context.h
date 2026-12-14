// carpet_detect_context.h
#pragma once
#include "yolov8_detect.h"
#include "transform_coordinates.h"
#include "debug.h"
#include "map.h"
#include <string>

struct DetectContext {
    bool initialized = false;
    std::string config_path;
    ConfigInfo config;
    Detector* detector = nullptr;
    CameraParameters* camera_params = nullptr;
    Debug* debuger = nullptr;
    visual_localization::PoseSampler *g_pose_sampler = nullptr;
};



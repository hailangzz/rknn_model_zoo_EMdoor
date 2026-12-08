// glassobstacle_detect_context.h
#pragma once
#include <string>
#include "yolov8_detect.h"
#include "transform_coordinates.h"
#include "debug.h"
#include "map.h"

struct DetectContext
{
    bool initialized = false;
    std::string config_path;
    ConfigInfo config;
    Detector *detector = nullptr;
    CameraParameters *camera_params = nullptr;
    Debug *debuger = nullptr;
    visual_localization::PoseSampler *g_pose_sampler = nullptr;
};



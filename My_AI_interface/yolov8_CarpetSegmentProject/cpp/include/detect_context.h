// carpet_detect_context.h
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
    // 跨帧稳定确认计数（配合 max_frame_threshold：命中+1 / 未命中-1）
    int frame_confirm_counter = 0;
};

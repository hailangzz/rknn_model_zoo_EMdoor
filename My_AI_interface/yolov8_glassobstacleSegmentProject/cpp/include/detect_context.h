// glassobstacle_detect_context.h
#pragma once
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include "yolov8_detect.h"
#include "transform_coordinates.h"
#include "debug.h"
#include "map.h"

struct BottomLineTemporalState
{
    bool valid = false;
    image_rect_t box{};
    std::vector<cv::Point> line;
    int miss_frames = 0;
};

struct DetectContext
{
    bool initialized = false;
    std::string config_path;
    ConfigInfo config;
    Detector *detector = nullptr;
    CameraParameters *camera_params = nullptr;
    Debug *debuger = nullptr;
    visual_localization::PoseSampler *g_pose_sampler = nullptr;
    // 下边缘飞帧抑制：上一帧已通过几何过滤的有效线
    BottomLineTemporalState bottom_line_track;
};



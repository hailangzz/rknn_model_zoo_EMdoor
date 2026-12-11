#pragma once

#include <opencv2/opencv.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <vector>


typedef struct
{
    int left;
    int top;
    int right;
    int bottom;

} ObjectTargetBox;


typedef struct
{
    float X;
    float Y;
    float Z;

} CameraCoordinate;


typedef struct
{
    ObjectTargetBox target_box;

    float prop;

    int cls_id;

    std::vector<CameraCoordinate> coords;

    std::vector<CameraCoordinate>
        add_edge_point_single_pixel_camera_coordinates;

    std::vector<std::vector<cv::Point>>
        object_contours_mark_point;

} ObjectCameraDetectResult;


bool base_model_init(
    const char *config_path);


bool base_reload_runtime_config();

/* 读取 cfg：是否由本配置控制地毯巡检 rosparam */

bool base_get_carpet_inspection_enable_ctrl_by_cfg();

/* 读取 cfg 中的地毯巡检开关值（仅 ctrl_by_cfg=true 时供 ROS 写入 rosparam） */

bool base_get_carpet_inspection_enable();


bool real_detect_infer(
    const cv::Mat &img,
    std::vector<ObjectCameraDetectResult> &results);


bool base_detect_infer(
    const cv::Mat &img,
    std::vector<ObjectCameraDetectResult> &results,
    const Eigen::Vector3d &position,
    const Eigen::Quaterniond &q);


void base_model_release();

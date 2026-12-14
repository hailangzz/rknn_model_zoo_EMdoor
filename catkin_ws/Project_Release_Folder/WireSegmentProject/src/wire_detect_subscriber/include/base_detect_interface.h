// yolov8_api.h
#pragma once
#include <opencv2/opencv.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <vector>

/* ================= box ================= */

typedef struct
{
    int left;
    int top;
    int right;
    int bottom;
} ObjectTargetBox;

// 定义单个 3D 坐标结构体
typedef struct {
    float X;
    float Y;
    float Z;
} CameraCoordinate;

// 定义检测结果结构体
typedef struct {
    ObjectTargetBox target_box;
    float prop;                     // 置信度
    int cls_id;                      // 类别 ID
    std::vector<CameraCoordinate> coords;      // 最多存储 4 个 3D 坐标点                // 实际存储的坐标点数量
    std::vector<CameraCoordinate> add_edge_point_single_pixel_camera_coordinates;     // 新增边缘点的轮廓相机坐标值
    std::vector<std::vector<cv::Point>>  object_contours_mark_point;   // 存储轮廓点集

} ObjectCameraDetectResult;

/* ================= 初始化 ================= */

bool base_model_init(
    const char *config_path);

/* ================= 运行时热加载 cfg（不重载模型） ================= */

bool base_reload_runtime_config();

/* 读取 cfg：是否由本配置控制线材巡检 rosparam */

bool base_get_wire_inspection_enable_ctrl_by_cfg();

/* 读取 cfg 中的线材巡检开关值（仅 ctrl_by_cfg=true 时供 ROS 写入 rosparam） */

bool base_get_wire_inspection_enable();

/* ================= 普通推理 ================= */

bool real_detect_infer(
    const cv::Mat &img,
    std::vector<ObjectCameraDetectResult> &results);

/* ================= 带位姿采样推理 ================= */

bool base_detect_infer(
    const cv::Mat &img,
    std::vector<ObjectCameraDetectResult> &results,
    const Eigen::Vector3d &position,
    const Eigen::Quaterniond &q);

/* ================= 无位姿推理 =================
 * 位姿仅用于存图的空间位置采样（位姿变化到一定程度才存图）。
 * 没有位姿输入时依然正常检测并输出结果，只是不做基于位置的存图。 */

bool base_detect_infer(
    const cv::Mat &img,
    std::vector<ObjectCameraDetectResult> &results);

/* ================= 释放 ================= */

void base_model_release();

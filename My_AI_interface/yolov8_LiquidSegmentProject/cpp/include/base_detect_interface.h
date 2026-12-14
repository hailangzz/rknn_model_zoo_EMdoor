// yolov8_api.h
#pragma once
#include <opencv2/opencv.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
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


bool base_model_init(const char* config_path);
/* 无位姿推理：位姿仅用于存图的空间位置采样，缺位姿时依然正常检测，只是不存图 */
bool base_detect_infer(const cv::Mat& img,std::vector<ObjectCameraDetectResult>& results);

/* 热加载 cfg.txt 中的运行期参数（阈值、存图开关/路径/帧率），线程安全 */
bool base_reload_runtime_config();
void base_model_release();

#ifdef __cplusplus
}
#endif

/* 带位姿推理：推理不依赖位姿；位姿变化达到阈值时才存图（避免相同位置/姿态重复存图） */
bool base_detect_infer(
    const cv::Mat &img,
    std::vector<ObjectCameraDetectResult> &results,
    const Eigen::Vector3d &position,
    const Eigen::Quaterniond &q);

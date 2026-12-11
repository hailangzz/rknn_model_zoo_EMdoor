#pragma once
#include <string>
#include "rknn_api.h"
#include "common.h"

#if defined(RV1106_1103)
typedef struct
{
    char *dma_buf_virt_addr;
    int dma_buf_fd;
    int size;
} rknn_dma_buf;
#endif

typedef struct
{
    rknn_context rknn_ctx;
    rknn_input_output_num io_num;
    rknn_tensor_attr *input_attrs;
    rknn_tensor_attr *output_attrs;
#if defined(RV1106_1103)
    rknn_tensor_mem *input_mems[1];
    rknn_tensor_mem *output_mems[9];
    rknn_dma_buf img_dma_buf;
#endif
#if defined(ZERO_COPY)
    rknn_tensor_mem *input_mems[1];
    rknn_tensor_mem *output_mems[9];
    rknn_tensor_attr *input_native_attrs;
    rknn_tensor_attr *output_native_attrs;
#endif
    int model_channel;
    int model_width;
    int model_height;
    int input_image_width;
    int input_image_height;
    bool is_quant;
} rknn_app_context_t;

struct ConfigInfo
{

    std::string task_name;
    std::string model_path;
    int input_width = 0;
    int input_height = 0;
    float score_threshold = 0.25f;
    int max_frame_threshold = 1;
    int BASE_AREA = 0; // 基础目标的classid，用于建图时，确认世界地图上障碍物构建，基础区域的重要程度

    float camera_z_axle_top_resize_rate = 1.0f; // 相机坐标系，Z轴远端缩放比例
    float camera_z_axle_polyfit_w0 = 0.0f;      // 多项式拟合，二次项系数
    float camera_z_axle_polyfit_w1 = 0.0f;      // 多项式拟合，一次项系数
    float camera_z_axle_polyfit_w2 = 0.0f;      // 多项式拟合，常数项系数

    float camera_fx = 0.0f;
    float camera_fy = 0.0f;
    float camera_cx = 0.0f;
    float camera_cy = 0.0f;
    float camera_H = 0.0f;
    float camera_pitch = 0.0f;
    float camera_D_0 = 0.0f;
    float camera_D_1 = 0.0f;
    float camera_D_2 = 0.0f;
    float camera_D_3 = 0.0f;
    float camera_D_4 = 0.0f;
    float camera_D_5 = 0.0f;
    float camera_D_6 = 0.0f;
    float camera_D_7 = 0.0f;

    // 后处理几何过滤（单位：米）
    // 最近像素深度 > max_detect_distance_m 的目标直接丢弃
    float max_detect_distance_m;
    // 最近像素深度过近（无效地面交点/异常）也丢弃
    float min_detect_distance_m;
    // 下边缘单点前向深度 Z 上限：超过则剔除该点（地面假设远距误差大）
    float max_edge_point_distance_m;
    // 有效边缘三维点最少数量
    int min_edge_points;
    // 目标地面投影宽度合法性范围
    float min_object_width_m;
    float max_object_width_m;
    // 目标估计高度下限（米）：用框高 + 最近深度针孔近似
    float min_object_height_m;

    // 玻璃底端接地线提取 / 悬空门窗
    // 按列取底部轮廓点时的水平采样步长（像素）
    int bottom_line_sample_step_px;
    // 底边 y 中值滤波窗口（奇数，越大越稳）
    int bottom_line_median_k;
    // 是否将底边拟合为直线（玻璃门底边近似直线，建图更稳）
    bool bottom_line_fit_straight;
    // 拟合直线上输出采样点数
    int bottom_line_fit_sample_num;
    // 拟合线与 mask 下沿重合容忍（像素）；只保留最长重合段
    int bottom_line_overlap_tol_px;
    // 下边缘时序稳定：相对上一帧有效线的中位 y 跳变阈值（像素）
    int bottom_line_temporal_max_jump_px;
    // 飞帧时 true=沿用上一帧有效线；false=丢弃本帧该目标
    bool bottom_line_temporal_hold_on_flyer;
    // 连续无有效输出超过该帧数后清空历史（避免拖影）
    int bottom_line_temporal_reset_miss;
    // (img_h - box.bottom)/img_h 超过该比例，视为底边未接地（悬空窗）
    float floating_bottom_gap_ratio;
    // 悬空时假设玻璃底边离地高度（米），用于射线与水平面求交
    float glass_floating_assume_height_m;

    float debug_score_threshold = 0.25f;
    std::string save_debug_images_path;
    std::string save_images_path_spatial_location_val;
    bool is_save_debug_images = false;
    int fps_limit = 5;

    // true=由本 cfg 写入/覆盖 rosparam；false=不写，只跟随系统侧
    bool glassobstacle_inspection_enable_ctrl_by_cfg;
    // 对应 rosparam: /task_manager/glassobstacle_inspection_enable
    bool glassobstacle_inspection_enable;
};

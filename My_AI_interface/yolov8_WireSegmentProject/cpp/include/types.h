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

    // 远距离过滤：使用已有地面投影结果中的前向距离 Z（米）
    bool enable_distance_filter;
    float min_object_distance_m;
    float max_object_distance_m;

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
    float debug_score_threshold = 0.25f;
    std::string save_debug_images_path;
    std::string save_images_path_spatial_location_val;
    bool is_save_debug_images = false;
    int fps_limit = 5;

    // true=由本 cfg 写入/覆盖 rosparam；false=不写，只跟随系统侧
    bool wire_inspection_enable_ctrl_by_cfg;
    // 对应 rosparam: /task_manager/wire_inspection_enable（仅 ctrl_by_cfg=true 时生效）
    bool wire_inspection_enable;
};

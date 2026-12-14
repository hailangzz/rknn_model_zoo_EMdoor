#include "carpet_detect_interface.h"
#include "detect_context.h"

#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include "image_drawing.h"

static DetectContext g_ctx;


inline float estimateDistance(float x)
{
    float polyfit_result;
    polyfit_result = g_ctx.config.camera_z_axle_top_resize_rate * x;
    polyfit_result = g_ctx.config.camera_z_axle_polyfit_w0 * x * x + g_ctx.config.camera_z_axle_polyfit_w1 * x + g_ctx.config.camera_z_axle_polyfit_w2;
    return polyfit_result;
}

bool carpet_model_init(const char* config_path)
{
    if (g_ctx.initialized) {
        printf("carpet model already initialized\n");
        return true;
    }
    std::string config_file_path(config_path);
    g_ctx.config = readConfig(config_file_path);
    init_post_process();

    g_ctx.detector = new Detector(g_ctx.config);
    g_ctx.camera_params = new CameraParameters(g_ctx.config);
    g_ctx.debuger = new Debug(g_ctx.config.save_debug_images_path,g_ctx.config.is_save_debug_images,g_ctx.config.fps_limit);


    g_ctx.debuger->checkRootDiskSpace();
    g_ctx.debuger->removeExpiredDirectories(
        g_ctx.config.save_debug_images_path);
    g_ctx.initialized = true;

    printf("carpet_model_init success\n");
    return true;
}

static int save_index = 0;   // 静态自增计数器

const char* save_dir = "./result_images";

bool carpet_detect_infer(const cv::Mat& img, std::vector<ObjectCameraDetectResult>& results)
{

    results.clear();

    if (!g_ctx.initialized || img.empty()) {
        printf("model not initialized or empty image\n");
        return false;
    }

    printf("cv::Mat img_rgb;");

    cv::Mat img_rgb;

    // 如果原图是 4 通道 RGBA，转换为 RGB
    if (img.channels() == 4) {
        cv::cvtColor(img, img_rgb, cv::COLOR_RGBA2RGB);
    } else if (img.channels() == 1) {
        cv::cvtColor(img, img_rgb, cv::COLOR_GRAY2RGB);
    } else {
        img_rgb = img;
    }

    image_buffer_t src_image;
    memset(&src_image, 0, sizeof(image_buffer_t));

    size_t buffer_size = img_rgb.total() * img_rgb.elemSize();

    // 使用 posix_memalign 分配对齐内存，避免 RGA 偶发日志
    if (posix_memalign((void**)&src_image.virt_addr, 64, buffer_size) != 0) {
        printf("failed to allocate aligned memory\n");
        return false;
    }

    // 初始化缓冲区
    memset(src_image.virt_addr, 0, buffer_size);

    // 拷贝图像数据
    memcpy(src_image.virt_addr, img_rgb.data, buffer_size);

    src_image.width  = img_rgb.cols;
    src_image.height = img_rgb.rows;
    src_image.format = IMAGE_FORMAT_RGB888; // 确保 RGA / NPU 支持
    src_image.size   = buffer_size;

    object_detect_result_list od_results;
    printf("will into inference_yolov8_model");

    // YOLOv8 推理
    int ret = g_ctx.detector->inference_yolov8_model(&src_image, &od_results);
    if (ret != 0) {
        printf("yolov8 inference failed\n");
        free(src_image.virt_addr);
        return false;
    }

    printf("box_max_prop = std::numeric_limits<float>::lowest();");

    float box_max_prop = std::numeric_limits<float>::lowest();
    // 遍历检测结果
    for (int i = 0; i < od_results.count; i++) {
        object_detect_result* det = &od_results.results[i];
        ObjectCameraDetectResult one;

        box_max_prop = std::max(box_max_prop, det->prop);

        // 坐标转换 （转换为，原始未矫正的，xyz尺寸值）
        g_ctx.camera_params->ObjectboxToCameraXYZ(det->box, det->camera_coordinates);

        one.prop   = det->prop;
        one.cls_id = g_ctx.config.CARPET_AREA;               // 同建图同事，确认的地毯区域目标ID，用于定义建图时的重要程度

        one.coords[0].X = det->camera_coordinates.left_top.X;
        one.coords[0].Y = det->camera_coordinates.left_top.Y;
        one.coords[0].Z = estimateDistance(det->camera_coordinates.left_top.Z);

        one.coords[1].X = det->camera_coordinates.right_top.X;
        one.coords[1].Y = det->camera_coordinates.right_top.Y;
        one.coords[1].Z = estimateDistance(det->camera_coordinates.right_top.Z);

        one.coords[2].X = det->camera_coordinates.right_bottom.X;
        one.coords[2].Y = det->camera_coordinates.right_bottom.Y;
        one.coords[2].Z = estimateDistance(det->camera_coordinates.right_bottom.Z);

        one.coords[3].X = det->camera_coordinates.left_bottom.X;
        one.coords[3].Y = det->camera_coordinates.left_bottom.Y;
        one.coords[3].Z = estimateDistance(det->camera_coordinates.left_bottom.Z);

        one.target_box.top    = det->box.top;
        one.target_box.bottom = det->box.bottom;
        one.target_box.left   = det->box.left;
        one.target_box.right  = det->box.right;


        for (int index = 0; index < 20; ++index) {
            const auto& src = det->camera_coordinates.add_edge_point_single_pixel_camera_coordinates[index];

            single_pixel_camera_coordinates dst = src;
            dst.Z = estimateDistance(src.Z);

            // 正确赋值
            one.add_edge_point_single_pixel_camera_coordinates[index].X = dst.X;
            one.add_edge_point_single_pixel_camera_coordinates[index].Y = dst.Y;
            one.add_edge_point_single_pixel_camera_coordinates[index].Z = dst.Z;

            printf("det->camera_coordinates.add_edge_point_single_pixel_camera_coordinates x:%.3f m, y:=%.3f m, z:=%.3f m\n", dst.X, dst.Y,dst.Z);

        }


        results.push_back(one);

        ObjectSize3D size;
        if (calcObjectSizeByAverage(one, size)) {
        }
    }

    if (g_ctx.debuger && box_max_prop > g_ctx.config.debug_score_threshold) {
        g_ctx.debuger->saveIfDetected(img, "hand_detect");
    }

    // // 调试输出

    free(src_image.virt_addr);


    return !results.empty();
}


//     // 确保图像连续存储

//     // OpenCV 默认 BGR，YOLOv8 model 需要 RGB

//     // 准备 image_buffer_t
//     image_buffer_t src_image;
//     size_t img_size = img_rgb.total() * img_rgb.elemSize();


//     // YOLOv8 推理
//     object_detect_result_list od_results;

//     // 可选：坐标转换

//     // 绘制检测框和文字
//     char text[256];
//         object_detect_result *det_result = &(od_results.results[i]);


//     // 保存结果图像

//     char save_path[256];


void carpet_model_release()
{
    if (!g_ctx.initialized)
        return;

    deinit_post_process();

    delete g_ctx.detector;
    delete g_ctx.camera_params;
    delete g_ctx.debuger;

    g_ctx.detector = nullptr;
    g_ctx.camera_params = nullptr;
    g_ctx.debuger = nullptr;

    g_ctx.initialized = false;

    printf("carpet_model_release finished\n");
}

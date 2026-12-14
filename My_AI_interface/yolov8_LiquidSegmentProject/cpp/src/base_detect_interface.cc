#include "debug.h"
#include "base_detect_interface.h"
#include "detect_context.h"

#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <mutex>
#include <exception>

#include "image_drawing.h"
#include "map.h"

static DetectContext g_ctx;
static std::mutex g_ctx_mutex;

// ================= 初始化 =================
bool base_model_init(const char *config_path)
{
    std::lock_guard<std::mutex> lock(g_ctx_mutex);

    if (g_ctx.initialized)
    {
        printf("liquid model already initialized\n");
        return true;
    }

    try
    {
        std::string config_file_path(config_path);
        g_ctx.config_path = config_file_path;
        g_ctx.config = readConfig(config_file_path);
        if (g_ctx.config.model_path.empty())
        {
            printf("config load failed or model_path empty: %s\n", config_path);
            return false;
        }

        init_post_process();

        g_ctx.detector = new Detector(g_ctx.config);
        g_ctx.camera_params = new CameraParameters(g_ctx.config);
        g_ctx.debuger = new Debug(g_ctx.config.save_debug_images_path, g_ctx.config.is_save_debug_images, g_ctx.config.fps_limit);


    g_ctx.debuger->checkRootDiskSpace();
    g_ctx.debuger->removeExpiredDirectories(
        g_ctx.config.save_debug_images_path);
        g_ctx.g_pose_sampler = new visual_localization::PoseSampler();
        g_ctx.initialized = true;

        printf("liquid_model_init success\n");
        return true;
    }
    catch (...)
    {
        printf("model init failed\n");
        deinit_post_process();
        delete g_ctx.detector;
        delete g_ctx.camera_params;
        delete g_ctx.debuger;
        delete g_ctx.g_pose_sampler;
        g_ctx.g_pose_sampler = nullptr;
        g_ctx.detector = nullptr;
        g_ctx.camera_params = nullptr;
        g_ctx.debuger = nullptr;
        g_ctx.initialized = false;
        return false;
    }
}

// ================= 热加载 =================
bool base_reload_runtime_config()
{
    std::string config_path;
    {
        std::lock_guard<std::mutex> lock(g_ctx_mutex);
        if (!g_ctx.initialized)
        {
            printf("[cfg] reload skipped: model not initialized\n");
            return false;
        }
        config_path = g_ctx.config_path;
    }
    if (config_path.empty())
    {
        printf("[cfg] reload skipped: empty config path\n");
        return false;
    }

    ConfigInfo new_cfg;
    try
    {
        new_cfg = readConfig(config_path);
    }
    catch (const std::exception &e)
    {
        // cfg.txt 正在被编辑/缺少字段时，readConfig 内部 std::stoi 会抛异常，不能让监控线程崩溃
        printf("[cfg] reload skipped: config parse error: %s\n", e.what());
        return false;
    }
    if (new_cfg.model_path.empty())
    {
        printf("[cfg] reload skipped: config unreadable or incomplete\n");
        return false;
    }

    std::lock_guard<std::mutex> lock(g_ctx_mutex);
    if (!g_ctx.initialized)
    {
        return false;
    }

    // 仅热更新运行期参数（不重载模型 / 相机对象）
    g_ctx.config.score_threshold = new_cfg.score_threshold;
    g_ctx.config.debug_score_threshold = new_cfg.debug_score_threshold;
    g_ctx.config.max_frame_threshold = new_cfg.max_frame_threshold;
    g_ctx.config.BASE_AREA = new_cfg.BASE_AREA;
    g_ctx.config.save_debug_images_path = new_cfg.save_debug_images_path;
    g_ctx.config.is_save_debug_images = new_cfg.is_save_debug_images;
    g_ctx.config.fps_limit = new_cfg.fps_limit;

    if (g_ctx.debuger)
    {
        g_ctx.debuger->setDebugImageSavePath(new_cfg.save_debug_images_path);
        g_ctx.debuger->setSaveDebugImages(new_cfg.is_save_debug_images);
        g_ctx.debuger->setFpsLimit(new_cfg.fps_limit);
        if (new_cfg.is_save_debug_images)
        {
            g_ctx.debuger->checkRootDiskSpace();
        }
    }

    printf("[cfg] reloaded: save_images=%d score=%.3f fps=%d BASE_AREA=%d\n",
           new_cfg.is_save_debug_images ? 1 : 0,
           new_cfg.score_threshold,
           new_cfg.fps_limit,
           new_cfg.BASE_AREA);
    return true;
}

// ================= 推理 =================
// 推理主体：调用方必须已持有 g_ctx_mutex。
// allow_save=false 时只检测不存图（位姿缺失，或位姿变化不足）。
static bool detect_locked(const cv::Mat &img, std::vector<ObjectCameraDetectResult> &results, bool allow_save)
{
    results.clear();

    if (!g_ctx.initialized || !g_ctx.detector || !g_ctx.camera_params || img.empty())
    {
        printf("model not initialized or empty image\n");
        return false;
    }

    cv::Mat img_rgb;

    if (img.channels() == 4)
    {
        cv::cvtColor(img, img_rgb, cv::COLOR_RGBA2RGB);
    }
    else if (img.channels() == 1)
    {
        cv::cvtColor(img, img_rgb, cv::COLOR_GRAY2RGB);
    }
    else
    {
        img_rgb = img.clone();
    }

    if (!img_rgb.isContinuous())
    {
        img_rgb = img_rgb.clone();
    }

    image_buffer_t src_image{};
    size_t buffer_size = img_rgb.total() * img_rgb.elemSize();

    if (posix_memalign((void **)&src_image.virt_addr, 64, buffer_size) != 0)
    {
        printf("failed to allocate aligned memory\n");
        return false;
    }

    memcpy(src_image.virt_addr, img_rgb.data, buffer_size);

    src_image.width = img_rgb.cols;
    src_image.height = img_rgb.rows;
    src_image.format = IMAGE_FORMAT_RGB888;
    src_image.size = buffer_size;

    object_detect_result_list od_results{};

    int ret = g_ctx.detector->inference_yolov8_model(&src_image, &od_results);
    if (ret != 0)
    {
        printf("yolov8 inference failed\n");
        free(src_image.virt_addr);
        return false;
    }

    // ================= 统计 =================
    float box_max_prop = std::numeric_limits<float>::lowest();

    // ================= 处理结果 =================
    for (int i = 0; i < od_results.count; i++)
    {

        object_detect_result *det = &od_results.results[i];

        // ---------- 最大置信度 ----------
        box_max_prop = std::max(box_max_prop, det->prop);

        // ---------- 阈值过滤 ----------
        if (det->prop < g_ctx.config.score_threshold)
        {
            continue;
        }

        // ⭐⭐⭐ seg 安全获取 ⭐⭐⭐
        object_segment_result *seg = nullptr;

        if (od_results.results_seg != nullptr &&
            i < od_results.count)
        {
            object_segment_result &seg_ref = od_results.results_seg[i];

            if (seg_ref.seg_mask != nullptr)
            {
                seg = &seg_ref;
            }
        }

        // ❗没有 seg 直接跳过（保持你原有策略）
        if (seg == nullptr)
        {
            continue;
        }

        ObjectCameraDetectResult one;

        std::vector<std::vector<cv::Point>> contours_mark_point;
        std::vector<std::vector<cv::Point>> contours_mark_point_filtered;
        std::vector<std::vector<cv::Point>> contours_mark_point_smoothed;

        extract_seg_mask_contours(seg, src_image.width, src_image.height, contours_mark_point);

        filter_mask_contours(contours_mark_point, contours_mark_point_filtered);

        if (contours_mark_point_filtered.empty())
        {
            continue;
        }

        contours_mark_point_smoothed.resize(contours_mark_point_filtered.size());
        for (size_t j = 0; j < contours_mark_point_filtered.size(); j++)
        {
            smoothContour(contours_mark_point_filtered[j],
                          contours_mark_point_smoothed[j]);
        }

        one.object_contours_mark_point = contours_mark_point_smoothed;

        memset(&det->camera_coordinates, 0, sizeof(box_camera_coordinates));

        g_ctx.camera_params->ObjectboxToCameraXYZ(det, contours_mark_point_smoothed);

        fillCameraDetectResult(det, one, g_ctx.config);

        if (!isEdgePointValid(one, 1.5f, 10))
        {
            continue;
        }

        results.push_back(one);
    }

    // ================= Debug 保存 =================
    if (allow_save && g_ctx.debuger && box_max_prop > g_ctx.config.debug_score_threshold)
    {
        g_ctx.debuger->saveIfDetected(img, "liquid_detect");
    }

    // ================= Debug 输出 =================
    AI_DETECT_LOG("od_results.count: %d\n", od_results.count);

    for (size_t i = 0; i < results.size(); i++)
    {
        const auto &det = results[i];
        AI_DETECT_LOG("det.cls_id:%d, det.prop:%f\n", det.cls_id, det.prop);
    }

    // ================= 安全释放 seg_mask =================
    if (od_results.results_seg != nullptr)
    {
        for (int i = 0; i < od_results.count; i++)
        {
            if (od_results.results_seg[i].seg_mask)
            {
                free(od_results.results_seg[i].seg_mask);
                od_results.results_seg[i].seg_mask = nullptr;
            }
        }
    }

    free(src_image.virt_addr);

    return !results.empty();
}

// ================= 无位姿推理 =================
// 位姿只用于存图的空间位置采样：缺位姿时依然正常检测，只是不存图。
bool base_detect_infer(const cv::Mat &img, std::vector<ObjectCameraDetectResult> &results)
{
    std::lock_guard<std::mutex> lock(g_ctx_mutex);
    return detect_locked(img, results, false);
}

// ================= 带位姿推理 =================
// 推理本身不依赖位姿；位置/朝向变化达到阈值（新区域）时才允许存图。
bool base_detect_infer(
    const cv::Mat &img,
    std::vector<ObjectCameraDetectResult> &results,
    const Eigen::Vector3d &position,
    const Eigen::Quaterniond &q)
{
    std::lock_guard<std::mutex> lock(g_ctx_mutex);

    bool need_save = false;
    if (g_ctx.initialized && g_ctx.g_pose_sampler)
    {
        need_save = g_ctx.g_pose_sampler->NeedSaveFrame(position, q);
    }
    return detect_locked(img, results, need_save);
}

// ================= 释放 =================
void base_model_release()
{
    std::lock_guard<std::mutex> lock(g_ctx_mutex);

    if (!g_ctx.initialized)
        return;

    deinit_post_process();

    delete g_ctx.detector;
    delete g_ctx.camera_params;
    delete g_ctx.debuger;
    delete g_ctx.g_pose_sampler;

    g_ctx.g_pose_sampler = nullptr;
    g_ctx.detector = nullptr;
    g_ctx.camera_params = nullptr;
    g_ctx.debuger = nullptr;
    g_ctx.initialized = false;

    printf("liquid_model_release finished\n");
}

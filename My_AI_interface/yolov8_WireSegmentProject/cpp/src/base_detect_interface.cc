#include "debug.h"
#include <mutex>
#include <exception>
#include "base_detect_interface.h"
#include "detect_context.h"

#include <algorithm>
#include <cmath>
#include <cfloat>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include "image_drawing.h"
#include "map.h"

static DetectContext g_ctx;

// 保护 g_ctx.config 中可被热加载修改的运行期参数。
// 写：监控线程 base_reload_runtime_config；读：推理线程 base_detect_infer / real_detect_infer。
// 推理侧每帧通过 snapshotConfig() 拷贝一份快照，整帧只使用快照，不长时间持锁。
static std::mutex g_cfg_mutex;

static ConfigInfo snapshotConfig()
{
    std::lock_guard<std::mutex> lock(g_cfg_mutex);
    return g_ctx.config;
}

// 取目标最近有效前向距离 Z（米）：优先边缘点，其次框角点。不改 3D 转换，只用已有结果。
static bool getNearestForwardDistanceM(const ObjectCameraDetectResult &one, float &z_out)
{
    float z_min = FLT_MAX;
    bool ok = false;

    auto consider = [&](float z) {
        if (!std::isfinite(z) || z <= 0.0f)
            return;
        if (z < z_min)
        {
            z_min = z;
            ok = true;
        }
    };

    for (const auto &p : one.add_edge_point_single_pixel_camera_coordinates)
        consider(p.Z);
    for (const auto &p : one.coords)
        consider(p.Z);

    if (ok)
        z_out = z_min;
    return ok;
}

static bool passDistanceFilter(const ObjectCameraDetectResult &one, const ConfigInfo &cfg)
{
    if (!cfg.enable_distance_filter)
        return true;

    float z_near = 0.0f;
    if (!getNearestForwardDistanceM(one, z_near))
    {
        AI_DETECT_LOG("[DistanceFilter] drop: no valid Z\n");
        return false;
    }

    if (z_near < cfg.min_object_distance_m || z_near > cfg.max_object_distance_m)
    {
        AI_DETECT_LOG("[DistanceFilter] drop: Z=%.3fm not in [%.3f, %.3f]\n",
               z_near, cfg.min_object_distance_m, cfg.max_object_distance_m);
        return false;
    }
    return true;
}

// max_frame_threshold: 命中+1 / 未命中-1，达到 ceil(N/2) 才对外输出
static void applyFrameConfirmFilter(std::vector<ObjectCameraDetectResult> &results, DetectContext &ctx, int max_frame_threshold)
{
    const int max_f = std::max(1, max_frame_threshold);
    const int need = (max_f + 1) / 2;

    if (!results.empty())
        ctx.frame_confirm_counter = std::min(ctx.frame_confirm_counter + 1, max_f);
    else
        ctx.frame_confirm_counter = std::max(ctx.frame_confirm_counter - 1, 0);

    if (ctx.frame_confirm_counter < need)
    {
        if (!results.empty())
        {
            AI_DETECT_LOG("[FrameConfirm] suppress: counter=%d need=%d (max_frame_threshold=%d)\n",
                   ctx.frame_confirm_counter, need, max_f);
        }
        results.clear();
    }
}

bool base_model_init(const char *config_path)
{
    if (g_ctx.initialized)
    {
        printf("wire model already initialized\n");
        return true;
    }
    std::string config_file_path(config_path);
    g_ctx.config_path = config_file_path;
    {
        ConfigInfo init_cfg = readConfig(config_file_path);
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        g_ctx.config = init_cfg;
    }
    if (g_ctx.config.model_path.empty())
    {
        printf("config load failed or model_path empty: %s\n", config_path);
        return false;
    }
    init_post_process();

    g_ctx.detector = new Detector(g_ctx.config);
    g_ctx.camera_params = new CameraParameters(g_ctx.config);

    g_ctx.debuger = new Debug(g_ctx.config.save_debug_images_path, g_ctx.config.is_save_debug_images, g_ctx.config.fps_limit);

    // 检查设备本地存储空间：剩余 < 5GB 时停止数据采集/图像存储
    g_ctx.debuger->checkRootDiskSpace();

    // ========================================================
    // 清理普通 debug 图片（按天数过期 + 目录总量滚动删除）
    g_ctx.debuger->removeExpiredDirectories(
        g_ctx.config.save_debug_images_path);

    // 清理空间位置采样图片（按天数过期 + 目录总量滚动删除）
    g_ctx.debuger->removeExpiredDirectories(
        g_ctx.config.save_images_path_spatial_location_val);

    g_ctx.g_pose_sampler = new visual_localization::PoseSampler();
    g_ctx.initialized = true;

    printf("wire_model_init success, ctrl_by_cfg=%d wire_enable=%d is_save_debug_images=%d\n",
           g_ctx.config.wire_inspection_enable_ctrl_by_cfg ? 1 : 0,
           g_ctx.config.wire_inspection_enable ? 1 : 0,
           g_ctx.config.is_save_debug_images ? 1 : 0);
    return true;
}

bool base_reload_runtime_config()
{
    if (!g_ctx.initialized)
    {
        printf("[cfg] reload skipped: model not initialized\n");
        return false;
    }
    if (g_ctx.config_path.empty())
    {
        printf("[cfg] reload skipped: empty config path\n");
        return false;
    }

    ConfigInfo new_cfg;
    try
    {
        new_cfg = readConfig(g_ctx.config_path);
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

    // 仅热更新运行期参数（不重载模型 / 相机对象）
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        g_ctx.config.score_threshold = new_cfg.score_threshold;
        g_ctx.config.debug_score_threshold = new_cfg.debug_score_threshold;
        g_ctx.config.max_frame_threshold = new_cfg.max_frame_threshold;
        g_ctx.config.enable_distance_filter = new_cfg.enable_distance_filter;
        g_ctx.config.min_object_distance_m = new_cfg.min_object_distance_m;
        g_ctx.config.max_object_distance_m = new_cfg.max_object_distance_m;
        g_ctx.config.BASE_AREA = new_cfg.BASE_AREA;
        g_ctx.config.save_debug_images_path = new_cfg.save_debug_images_path;
        g_ctx.config.save_images_path_spatial_location_val = new_cfg.save_images_path_spatial_location_val;
        g_ctx.config.is_save_debug_images = new_cfg.is_save_debug_images;
        g_ctx.config.fps_limit = new_cfg.fps_limit;
        g_ctx.config.wire_inspection_enable_ctrl_by_cfg =
            new_cfg.wire_inspection_enable_ctrl_by_cfg;
        g_ctx.config.wire_inspection_enable = new_cfg.wire_inspection_enable;
        g_ctx.config.task_name = new_cfg.task_name;
    }

    if (g_ctx.debuger)
    {
        g_ctx.debuger->setSaveDebugImages(new_cfg.is_save_debug_images);
        g_ctx.debuger->setFpsLimit(new_cfg.fps_limit);
        if (new_cfg.is_save_debug_images)
        {
            g_ctx.debuger->checkRootDiskSpace();
        }
    }

    printf("[cfg] reloaded: save_images=%d ctrl_by_cfg=%d wire_enable=%d score=%.3f fps=%d BASE_AREA=%d "
           "dist_filter=%d Z=[%.2f,%.2f] max_frame=%d\n",
           new_cfg.is_save_debug_images ? 1 : 0,
           new_cfg.wire_inspection_enable_ctrl_by_cfg ? 1 : 0,
           new_cfg.wire_inspection_enable ? 1 : 0,
           new_cfg.score_threshold,
           new_cfg.fps_limit,
           new_cfg.BASE_AREA,
           new_cfg.enable_distance_filter ? 1 : 0,
           new_cfg.min_object_distance_m,
           new_cfg.max_object_distance_m,
           new_cfg.max_frame_threshold);
    return true;
}

bool base_get_wire_inspection_enable_ctrl_by_cfg()
{
    if (!g_ctx.initialized)
    {
        return false;
    }
    std::lock_guard<std::mutex> lock(g_cfg_mutex);
    return g_ctx.config.wire_inspection_enable_ctrl_by_cfg;
}

bool base_get_wire_inspection_enable()
{
    if (!g_ctx.initialized)
    {
        return false;
    }
    std::lock_guard<std::mutex> lock(g_cfg_mutex);
    return g_ctx.config.wire_inspection_enable;
}

// ============================================================
// 原始推理接口
// ============================================================
// bool base_detect_infer_real(
bool real_detect_infer(
    const cv::Mat &img,
    std::vector<ObjectCameraDetectResult> &results)
{
    results.clear();

    // 整帧使用同一份配置快照，避免与热加载线程并发读写 g_ctx.config
    ConfigInfo cfg = snapshotConfig();

    // ========================================================
    // 安全检查
    // ========================================================

    if (!g_ctx.initialized ||
        !g_ctx.detector ||
        !g_ctx.camera_params ||
        img.empty())
    {
        printf("model not initialized or empty image\n");
        return false;
    }

    // ========================================================
    // Mat处理
    // ========================================================

    cv::Mat img_rgb;

    if (img.channels() == 4)
    {
        cv::cvtColor(
            img,
            img_rgb,
            cv::COLOR_RGBA2RGB);
    }
    else if (img.channels() == 1)
    {
        cv::cvtColor(
            img,
            img_rgb,
            cv::COLOR_GRAY2RGB);
    }
    else
    {
        img_rgb = img;
    }

    if (!img_rgb.isContinuous())
    {
        img_rgb = img_rgb.clone();
    }

    // ========================================================
    // 构造输入
    // ========================================================

    image_buffer_t src_image;

    memset(
        &src_image,
        0,
        sizeof(image_buffer_t));

    size_t buffer_size =
        img_rgb.total() *
        img_rgb.elemSize();

    if (posix_memalign(
            (void **)&src_image.virt_addr,
            64,
            buffer_size) != 0)
    {
        printf("failed to allocate aligned memory\n");
        return false;
    }

    memcpy(
        src_image.virt_addr,
        img_rgb.data,
        buffer_size);

    src_image.width =
        img_rgb.cols;

    src_image.height =
        img_rgb.rows;

    src_image.format =
        IMAGE_FORMAT_RGB888;

    src_image.size =
        buffer_size;

    // ========================================================
    // 推理
    // ========================================================

    object_detect_result_list od_results;

    memset(
        &od_results,
        0,
        sizeof(od_results));

    int ret =
        g_ctx.detector->inference_yolov8_model(
            &src_image,
            &od_results);

    if (ret != 0)
    {
        printf("yolov8 inference failed\n");

        free(src_image.virt_addr);

        return false;
    }

    // 数据回传时，调试信息里的mark轮廓和类别id也一并回传，主要用于分析空间位置符合条件时，检测结果的有效性，以及空间位置不符合条件时，是否存在高置信度的检测结果
    std::vector<std::vector<cv::Point>> debug_all_contours;
    std::vector<int> debug_all_cls_ids;

    // ========================================================
    // 统计
    // ========================================================

    // float box_max_prop = std::numeric_limits<float>::lowest();
    float box_max_prop = 0.0f;

    // ========================================================
    // 遍历检测结果
    // ========================================================

    for (int i = 0; i < od_results.count; i++)
    {
        if (!od_results.results)
        {
            printf("results is null!\n");
            break;
        }

        object_detect_result *det =
            &od_results.results[i];

        box_max_prop =
            std::max(
                box_max_prop,
                det->prop);

        // 阈值过滤
        if (det->prop <
            cfg.score_threshold)
        {
            continue;
        }

        if (!od_results.results_seg)
        {
            printf("results_seg is null!\n");
            continue;
        }

        object_segment_result *seg =
            &od_results.results_seg[i];

        if (!seg || !seg->seg_mask)
        {
            printf("seg mask invalid, skip det[%d]\n", i);
            continue;
        }

        ObjectCameraDetectResult one;

        std::vector<std::vector<cv::Point>> contours;

        std::vector<std::vector<cv::Point>> contours_filtered;

        std::vector<std::vector<cv::Point>> contours_smoothed;

        // ====================================================
        // 提取轮廓
        // ====================================================

        extract_seg_mask_contours(
            seg,
            src_image.width,
            src_image.height,
            contours);

        // ====================================================
        // 过滤轮廓
        // ====================================================

        filter_mask_contours(
            contours,
            contours_filtered);

        // 空轮廓：不输出该目标（避免仅有框、无可用地点）
        if (contours_filtered.empty())
        {
            AI_DETECT_LOG("[ContourFilter] drop det[%d]: empty contours after filter\n", i);
            continue;
        }

        // ====================================================
        // 平滑轮廓
        // ====================================================

        contours_smoothed.resize(
            contours_filtered.size());

        for (size_t j = 0;
             j < contours_filtered.size();
             j++)
        {
            // 局部凸包平滑
            smoothContourOuterOnly(
                contours_filtered[j],
                contours_smoothed[j]);
        }

        // ====================================================
        // 存储轮廓
        // ====================================================

        one.object_contours_mark_point =
            contours_smoothed;

        memset(
            &det->camera_coordinates,
            0,
            sizeof(box_camera_coordinates));

        // ====================================================
        // 转换相机坐标（不改转换实现，仅消费结果）
        // ====================================================

        g_ctx.camera_params->ObjectboxToCameraXYZ(
            det,
            contours_smoothed);

        // ====================================================
        // 填充结果
        // ====================================================

        fillCameraDetectResult(
            det,
            one,
            cfg);

        // 远距离过滤：基于已有地面投影 Z（摄像头前方地面距离）
        if (!passDistanceFilter(one, cfg))
        {
            continue;
        }

        results.push_back(one);

        // 写入调试信息里的mark轮廓和类别id，主要用于分析空间位置符合条件时，检测结果的有效性
        for (const auto &contour : contours_smoothed)
        {
            debug_all_contours.push_back(contour);
            debug_all_cls_ids.push_back(det->cls_id);
        }

        // ====================================================
        // 尺寸计算
        // ====================================================

        ObjectSize3D size;
        // 进行尺寸计算，主要用于过滤掉一些不合理的检测结果（例如过大或过小的区域），以及为后续的跟踪和分析提供尺寸信息
        calcObjectSizeByAverage(
            one,
            size);
    }

    // 跨帧稳定确认（使用 cfg: max_frame_threshold）
    applyFrameConfirmFilter(results, g_ctx, cfg.max_frame_threshold);

    // ========================================================
    // Debug保存
    // ========================================================

    if (g_ctx.debuger) // 调试模式下
    {
        if (g_ctx.g_pose_sampler->IsPoseSaveImage) // 空间位置符合条件
        {
            // target_status: 判断当前图像的目标状态
            TargetStatus target_status;
            if (box_max_prop > cfg.score_threshold)
            {
                target_status = TargetStatus::EXISTS;
            }
            else if (box_max_prop > cfg.debug_score_threshold)
            {
                target_status = TargetStatus::MIDDLE;
            }
            else
            {
                // 由于在yolov8_detect中BOX_THRESH设置为0.35，因此此处confidence已被过滤掉，一直为0，所以当置信度较低时，直接归为NONE状态
                target_status = TargetStatus::NONE;
            }

            g_ctx.debuger->updateSavedPoseImageCount(target_status); // 更新基于空间的，图像目标有效性计数

            std::string task_name = cfg.task_name;

            std::string save_sample_info_string = g_ctx.debuger->set_ai_capture_save_info(g_ctx.debuger->device_id_sn, task_name, TargetStatusToStr(target_status), box_max_prop); // 设置AI自动化迭代的图像保存信息

            g_ctx.debuger->saveSegLabel(
                img,
                debug_all_contours,
                debug_all_cls_ids,
                task_name,
                save_sample_info_string,
                target_status);
        }
    }

    // ========================================================
    // Debug输出
    // ========================================================

    AI_DETECT_LOG("od_results.count: %d\n",
           od_results.count);

    for (size_t i = 0;
         i < results.size();
         i++)
    {
        AI_DETECT_LOG("det.cls_id:%d, det.prop:%f\n",
               results[i].cls_id,
               results[i].prop);
    }

    // ========================================================
    // 释放 seg mask
    // ========================================================

    if (od_results.results_seg)
    {
        for (int i = 0;
             i < od_results.count;
             i++)
        {
            if (od_results.results_seg[i].seg_mask)
            {
                free(
                    od_results.results_seg[i].seg_mask);

                od_results.results_seg[i].seg_mask =
                    nullptr;
            }
        }
    }

    // ========================================================
    // 释放输入
    // ========================================================

    free(src_image.virt_addr);

    return !results.empty();
}

// ============================================================
// 新增：带空间位姿采样的推理接口
// ============================================================

bool base_detect_infer(
    const cv::Mat &img,
    std::vector<ObjectCameraDetectResult> &results,
    const Eigen::Vector3d &position,
    const Eigen::Quaterniond &q)
{
    // base_detect_infer guard: avoid null deref before init
    if (!g_ctx.initialized || !g_ctx.g_pose_sampler || !g_ctx.debuger)
    {
        results.clear();
        return false;
    }

    // ========================================================
    // 判断是否需要保存/推理
    // ========================================================

    // 路径字符串在锁内拷贝，防止与热加载线程的赋值并发
    std::string debug_path;
    std::string spatial_path;
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        debug_path = g_ctx.config.save_debug_images_path;
        spatial_path = g_ctx.config.save_images_path_spatial_location_val;
    }

    g_ctx.g_pose_sampler->IsPoseSaveImage =
        g_ctx.g_pose_sampler->NeedSaveFrame(
            position,
            q);
    // 当空间位置状态，不符合图像存储条件时；
    if (!g_ctx.g_pose_sampler->IsPoseSaveImage)
    {
        g_ctx.debuger->setDebugImageSavePath(debug_path);

        AI_DETECT_LOG("skip infer, duplicated pose area\n");
    }
    // 当空间位置状态，符合图像存储条件时；
    else
    {
        g_ctx.debuger->setDebugImageSavePath(spatial_path);
    }

    // ========================================================
    // 调用原始推理
    // ========================================================
    AI_DETECT_LOG("Calling real_detect_infer\n");
    return real_detect_infer(
        img,
        results);
}

// 无位姿推理：位姿只用于存图的空间位置采样，缺少位姿时仍正常检测，
// 但无法判断位置变化，因此不做基于位置的存图。
bool base_detect_infer(
    const cv::Mat &img,
    std::vector<ObjectCameraDetectResult> &results)
{
    if (!g_ctx.initialized || !g_ctx.g_pose_sampler || !g_ctx.debuger)
    {
        results.clear();
        return false;
    }

    // 路径字符串在锁内拷贝，防止与热加载线程的赋值并发
    std::string debug_path;
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        debug_path = g_ctx.config.save_debug_images_path;
    }

    g_ctx.g_pose_sampler->IsPoseSaveImage = false;
    g_ctx.debuger->setDebugImageSavePath(debug_path);

    AI_DETECT_LOG("Calling real_detect_infer (no pose)\n");
    return real_detect_infer(
        img,
        results);
}

// == == == == == == == == == == == == == == == == == == == == == == == == == == == == == ==
//     模型释放 == == == == == == == == == == == == == == == == == == == == == == == == == == == == == ==

void base_model_release()
{
    if (!g_ctx.initialized)
    {
        return;
    }

    deinit_post_process();

    delete g_ctx.detector;
    delete g_ctx.camera_params;
    delete g_ctx.debuger;
    delete g_ctx.g_pose_sampler;

    g_ctx.detector = nullptr;
    g_ctx.camera_params = nullptr;
    g_ctx.debuger = nullptr;
    g_ctx.g_pose_sampler = nullptr;
    g_ctx.initialized = false;

    printf("wire_model_release finished\n");
}

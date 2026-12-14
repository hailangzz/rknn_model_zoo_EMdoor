#include "debug.h"
#include <mutex>
#include <exception>
#include "base_detect_interface.h"
#include "detect_context.h"

#include <algorithm>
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

bool base_model_init(const char *config_path)
{
    if (g_ctx.initialized)
    {
        printf("glassobstacle model already initialized\n");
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

    // 检查设备本地存储空间：剩余 < 5GB 时停止图像存储
    g_ctx.debuger->checkRootDiskSpace();

    // 按日期清理过期存图目录
    g_ctx.debuger->removeExpiredDirectories(
        g_ctx.config.save_debug_images_path);
    g_ctx.debuger->removeExpiredDirectories(
        g_ctx.config.save_images_path_spatial_location_val);

    g_ctx.g_pose_sampler = new visual_localization::PoseSampler();
    g_ctx.initialized = true;

    printf("glassobstacle_model_init success, ctrl_by_cfg=%d glass_enable=%d save_images=%d max_dist=%.2f sizeof(Result)=%zu\n",
           g_ctx.config.glassobstacle_inspection_enable_ctrl_by_cfg ? 1 : 0,
           g_ctx.config.glassobstacle_inspection_enable ? 1 : 0,
           g_ctx.config.is_save_debug_images ? 1 : 0,
           g_ctx.config.max_detect_distance_m,
           sizeof(ObjectCameraDetectResult));
    return true;
}

size_t base_detect_result_sizeof()
{
    return sizeof(ObjectCameraDetectResult);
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
        g_ctx.config.BASE_AREA = new_cfg.BASE_AREA;
        g_ctx.config.max_detect_distance_m = new_cfg.max_detect_distance_m;
        g_ctx.config.min_detect_distance_m = new_cfg.min_detect_distance_m;
        g_ctx.config.max_edge_point_distance_m = new_cfg.max_edge_point_distance_m;
        g_ctx.config.min_edge_points = new_cfg.min_edge_points;
        g_ctx.config.min_object_width_m = new_cfg.min_object_width_m;
        g_ctx.config.max_object_width_m = new_cfg.max_object_width_m;
        g_ctx.config.min_object_height_m = new_cfg.min_object_height_m;
        g_ctx.config.bottom_line_sample_step_px = new_cfg.bottom_line_sample_step_px;
        g_ctx.config.bottom_line_median_k = new_cfg.bottom_line_median_k;
        g_ctx.config.bottom_line_fit_straight = new_cfg.bottom_line_fit_straight;
        g_ctx.config.bottom_line_fit_sample_num = new_cfg.bottom_line_fit_sample_num;
        g_ctx.config.bottom_line_overlap_tol_px = new_cfg.bottom_line_overlap_tol_px;
        g_ctx.config.bottom_line_temporal_max_jump_px = new_cfg.bottom_line_temporal_max_jump_px;
        g_ctx.config.bottom_line_temporal_hold_on_flyer = new_cfg.bottom_line_temporal_hold_on_flyer;
        g_ctx.config.bottom_line_temporal_reset_miss = new_cfg.bottom_line_temporal_reset_miss;
        g_ctx.config.floating_bottom_gap_ratio = new_cfg.floating_bottom_gap_ratio;
        g_ctx.config.glass_floating_assume_height_m = new_cfg.glass_floating_assume_height_m;
        g_ctx.config.save_debug_images_path = new_cfg.save_debug_images_path;
        g_ctx.config.save_images_path_spatial_location_val = new_cfg.save_images_path_spatial_location_val;
        g_ctx.config.is_save_debug_images = new_cfg.is_save_debug_images;
        g_ctx.config.fps_limit = new_cfg.fps_limit;
        g_ctx.config.glassobstacle_inspection_enable_ctrl_by_cfg =
            new_cfg.glassobstacle_inspection_enable_ctrl_by_cfg;
        g_ctx.config.glassobstacle_inspection_enable = new_cfg.glassobstacle_inspection_enable;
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

    printf("[cfg] reloaded: save_images=%d ctrl_by_cfg=%d glass_enable=%d score=%.3f max_dist=%.2f edge_z_max=%.2f fps=%d\n",
           new_cfg.is_save_debug_images ? 1 : 0,
           new_cfg.glassobstacle_inspection_enable_ctrl_by_cfg ? 1 : 0,
           new_cfg.glassobstacle_inspection_enable ? 1 : 0,
           new_cfg.score_threshold,
           new_cfg.max_detect_distance_m,
           new_cfg.max_edge_point_distance_m,
           new_cfg.fps_limit);
    return true;
}

bool base_get_glassobstacle_inspection_enable_ctrl_by_cfg()
{
    if (!g_ctx.initialized)
    {
        return false;
    }
    std::lock_guard<std::mutex> lock(g_cfg_mutex);
    return g_ctx.config.glassobstacle_inspection_enable_ctrl_by_cfg;
}

bool base_get_glassobstacle_inspection_enable()
{
    if (!g_ctx.initialized)
    {
        return false;
    }
    std::lock_guard<std::mutex> lock(g_cfg_mutex);
    return g_ctx.config.glassobstacle_inspection_enable;
}

// ============================================================
// 原始推理接口
// ============================================================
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

    // 若节点与 .so 使用了不同版本的 ObjectCameraDetectResult，push_back 会直接把堆写坏
    // 这里无法读取“调用方 sizeof”，只能在节点侧用 base_detect_result_sizeof() 比对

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

    float box_max_prop = 0.0f;

    // OfflineVis 对齐：合并 mask 在 results_seg[0]，先做框内主 mark 误检过滤
    uint8_t *combined_mask = nullptr;
    if (od_results.count >= 1 && od_results.results_seg[0].seg_mask)
    {
        combined_mask = od_results.results_seg[0].seg_mask;
        filterSmallMarkBlobsInBoxes(
            combined_mask,
            src_image.width,
            src_image.height,
            od_results);
    }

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

        // 置信度阈值过滤
        if (det->prop <
            cfg.score_threshold)
        {
            continue;
        }

        if (!combined_mask)
        {
            printf("combined seg_mask is null!\n");
            continue;
        }

        ObjectCameraDetectResult one;

        // ====================================================
        // OfflineVis：融合下边缘线（拟合 ∩ mask 下沿重合段）
        // 作为 mark 输出；失败则回退框底边
        // ====================================================

        std::vector<cv::Point> bottom_line;
        bool ok = extractStableGlassBottomLineFromMask(
            combined_mask,
            src_image.width,
            src_image.height,
            det->box,
            cfg.bottom_line_sample_step_px,
            cfg.bottom_line_median_k,
            cfg.bottom_line_fit_straight,
            cfg.bottom_line_fit_sample_num,
            cfg.bottom_line_overlap_tol_px,
            bottom_line);
        if (!ok)
        {
            extractBBoxBottomLine(
                det->box,
                cfg.bottom_line_fit_sample_num,
                bottom_line);
            AI_DETECT_LOG("[glass] box%d: fallback bbox bottom line, pts=%zu prop=%.3f\n",
                   i, bottom_line.size(), det->prop);
        }
        if (bottom_line.size() < 2)
        {
            AI_DETECT_LOG("[filter] reject: empty bottom line, prop=%.3f\n", det->prop);
            continue;
        }

        // 时序稳定：相对上一帧有效线下边缘跳变过大 → 飞帧抑制
        float jump_px = 0.f;
        const bool temporal_ok = stabilizeGlassBottomLineTemporal(
            bottom_line,
            det->box,
            g_ctx.bottom_line_track.valid ? &g_ctx.bottom_line_track.line : nullptr,
            g_ctx.bottom_line_track.valid ? &g_ctx.bottom_line_track.box : nullptr,
            cfg.bottom_line_temporal_max_jump_px,
            cfg.bottom_line_temporal_hold_on_flyer,
            &jump_px);
        if (!temporal_ok)
        {
            AI_DETECT_LOG("[filter] reject: bottom-line temporal flyer jump=%.1fpx prop=%.3f\n",
                   jump_px, det->prop);
            continue;
        }

        std::vector<std::vector<cv::Point>> contours_keep;
        contours_keep.push_back(bottom_line);
        one.object_contours_mark_point = contours_keep;

        memset(&det->camera_coordinates, 0, sizeof(det->camera_coordinates));
        g_ctx.camera_params->ObjectboxToCameraXYZ(det, contours_keep);
        fillCameraDetectResult(det, one, cfg);

        if (det->camera_coordinates.add_edge_point_single_pixel_camera_coordinates)
        {
            free(det->camera_coordinates.add_edge_point_single_pixel_camera_coordinates);
            det->camera_coordinates.add_edge_point_single_pixel_camera_coordinates = nullptr;
            det->camera_coordinates.add_edge_point_num = 0;
        }

        float nearest_check = -1.0f;
        if (!isGlassObstacleValid(one, cfg, &nearest_check))
        {
            continue;
        }

        ObjectSize3D size{};
        const float width =
            calcObjectSizeByAverage(one, size) ? size.width : -1.0f;
        AI_DETECT_LOG("[glass] bottom-line cnt=%zu edge_pts=%zu width=%.3fm nearest=%.3fm prop=%.3f jump=%.1fpx\n",
               one.object_contours_mark_point.empty()
                   ? 0
                   : one.object_contours_mark_point[0].size(),
               one.add_edge_point_single_pixel_camera_coordinates.size(),
               width,
               nearest_check,
               one.prop,
               jump_px);

        // 仅在几何过滤通过后更新时序轨迹
        g_ctx.bottom_line_track.valid = true;
        g_ctx.bottom_line_track.box = det->box;
        g_ctx.bottom_line_track.line = bottom_line;
        g_ctx.bottom_line_track.miss_frames = 0;

        results.push_back(std::move(one));

        for (const auto &contour : one.object_contours_mark_point)
        {
            debug_all_contours.push_back(contour);
            debug_all_cls_ids.push_back(det->cls_id);
        }
    }

    // 本帧无有效玻璃输出：累计 miss，超时清空历史避免拖影
    if (results.empty() && g_ctx.bottom_line_track.valid)
    {
        g_ctx.bottom_line_track.miss_frames++;
        if (g_ctx.bottom_line_track.miss_frames >=
            std::max(1, cfg.bottom_line_temporal_reset_miss))
        {
            AI_DETECT_LOG("[glass] bottom-line track reset after miss=%d\n",
                   g_ctx.bottom_line_track.miss_frames);
            g_ctx.bottom_line_track = BottomLineTemporalState{};
        }
    }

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

    AI_DETECT_LOG("od_results.count: %d, kept: %zu\n",
           od_results.count,
           results.size());

    for (size_t i = 0;
         i < results.size();
         i++)
    {
        const float nearest = getNearestDetectDistance(results[i]);
        ObjectSize3D size{};
        const float width = calcObjectSizeByAverage(results[i], size) ? size.width : -1.0f;
        AI_DETECT_LOG("det.cls_id:%d, det.prop:%f, nearest:%.3fm, width:%.3fm\n",
               results[i].cls_id,
               results[i].prop,
               nearest,
               width);
    }

    // ========================================================
    // 释放 seg mask（extract 可能已释放，这里兜底）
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
            releaseDetectEdgePoints(&od_results.results[i]);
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

    printf("glassobstacle_model_release finished\n");
}

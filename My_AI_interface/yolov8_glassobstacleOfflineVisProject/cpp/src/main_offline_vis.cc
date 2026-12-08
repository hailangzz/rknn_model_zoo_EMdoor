/**
 * 玻璃障碍物离线可视化
 * - 批量读取板端指定目录图片
 * - 推理 / mark 解码对齐 examples/yolov8_seg_glassobstacle
 * - 每个目标框内只保留主 mark，过滤其余小误检块
 * - 用 col-maxy（按列 max-y + 中值 + 可选 Huber 直线拟合）提取下边缘并输出
 */

#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <unordered_map>
#include <vector>

#include <opencv2/opencv.hpp>

#include "file_utils.h"
#include "image_drawing.h"
#include "image_utils.h"
#include "yolov8_seg.h"

namespace {

bool makeDirs(const std::string &path)
{
    if (path.empty())
        return false;
    std::string cur;
    for (size_t i = 0; i < path.size(); ++i)
    {
        cur.push_back(path[i]);
        if (path[i] == '/' || i + 1 == path.size())
        {
            if (cur.empty() || cur == "/")
                continue;
            struct stat st;
            if (stat(cur.c_str(), &st) != 0)
            {
                if (mkdir(cur.c_str(), 0777) != 0)
                {
                    struct stat st2;
                    if (stat(cur.c_str(), &st2) != 0)
                        return false;
                }
            }
        }
    }
    return true;
}

std::string toLower(std::string s)
{
    for (char &c : s)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

bool isImageFile(const std::string &name)
{
    const std::string n = toLower(name);
    return n.size() > 4 &&
           (n.rfind(".jpg") == n.size() - 4 ||
            n.rfind(".png") == n.size() - 4 ||
            n.rfind(".bmp") == n.size() - 4 ||
            n.rfind(".jpeg") == n.size() - 5);
}

std::vector<std::string> listImages(const std::string &dir)
{
    std::vector<std::string> out;
    DIR *dp = opendir(dir.c_str());
    if (!dp)
        return out;
    while (dirent *ent = readdir(dp))
    {
        if (ent->d_name[0] == '.')
            continue;
        const std::string name = ent->d_name;
        if (!isImageFile(name))
            continue;
        out.push_back(dir + "/" + name);
    }
    closedir(dp);
    std::sort(out.begin(), out.end());
    return out;
}

std::string basenameNoExt(const std::string &path)
{
    size_t slash = path.find_last_of('/');
    std::string name = (slash == std::string::npos) ? path : path.substr(slash + 1);
    size_t dot = name.find_last_of('.');
    if (dot != std::string::npos)
        name = name.substr(0, dot);
    return name;
}

std::unordered_map<std::string, std::string> loadKvConfig(const std::string &filename)
{
    std::unordered_map<std::string, std::string> config;
    std::ifstream file(filename);
    if (!file.is_open())
        return config;

    std::string line;
    while (std::getline(file, line))
    {
        auto ltrim = [](std::string &s) {
            size_t p = s.find_first_not_of(" \t\r\n");
            if (p == std::string::npos)
            {
                s.clear();
                return;
            }
            s.erase(0, p);
        };
        ltrim(line);
        if (line.empty() || line[0] == '#' ||
            (line.size() >= 2 && line[0] == '/' && line[1] == '/'))
            continue;

        std::istringstream iss(line);
        std::string key, value;
        if (!std::getline(iss, key, '=') || !std::getline(iss, value))
            continue;

        auto comment_pos = value.find("//");
        if (comment_pos != std::string::npos)
            value = value.substr(0, comment_pos);

        auto trim = [](std::string &s) {
            size_t b = s.find_first_not_of(" \t\r\n");
            size_t e = s.find_last_not_of(" \t\r\n");
            if (b == std::string::npos)
            {
                s.clear();
                return;
            }
            s = s.substr(b, e - b + 1);
        };
        trim(key);
        trim(value);
        if (!key.empty())
            config[key] = value;
    }
    return config;
}

// 每个目标框内：只保留最大主 mark（及面积接近主体的大块），去掉其余小飞点误检
void filterSmallMarkBlobsInBoxes(
    uint8_t *seg_mask,
    int width,
    int height,
    const object_detect_result_list &od_results,
    int min_area = 50,
    float keep_ratio = 0.35f)
{
    if (!seg_mask || width <= 1 || height <= 1 || od_results.count <= 0)
        return;

    cv::Mat full(height, width, CV_8UC1, seg_mask);

    for (int i = 0; i < od_results.count; ++i)
    {
        const image_rect_t &box = od_results.results[i].box;
        const int x1 = std::max(0, box.left);
        const int y1 = std::max(0, box.top);
        const int x2 = std::min(width, box.right);
        const int y2 = std::min(height, box.bottom);
        if (x2 - x1 <= 1 || y2 - y1 <= 1)
            continue;

        const cv::Rect roi(x1, y1, x2 - x1, y2 - y1);
        cv::Mat roi_mask = full(roi).clone();

        cv::Mat bin;
        cv::threshold(roi_mask, bin, 0, 255, cv::THRESH_BINARY);

        cv::Mat labels, stats, centroids;
        const int n_labels =
            cv::connectedComponentsWithStats(bin, labels, stats, centroids, 8, CV_32S);
        if (n_labels <= 1)
        {
            full(roi).setTo(0);
            printf("[offline] box%d: empty mark in box, cleared\n", i);
            continue;
        }

        int best_label = 1;
        int best_area = stats.at<int>(1, cv::CC_STAT_AREA);
        for (int lb = 2; lb < n_labels; ++lb)
        {
            const int a = stats.at<int>(lb, cv::CC_STAT_AREA);
            if (a > best_area)
            {
                best_area = a;
                best_label = lb;
            }
        }

        if (best_area < std::max(1, min_area))
        {
            full(roi).setTo(0);
            printf("[offline] box%d: main mark too small area=%d, cleared\n", i, best_area);
            continue;
        }

        cv::Mat keep_bin = cv::Mat::zeros(bin.size(), CV_8UC1);
        int kept = 0;
        for (int lb = 1; lb < n_labels; ++lb)
        {
            const int a = stats.at<int>(lb, cv::CC_STAT_AREA);
            const bool is_main = (lb == best_label);
            const bool is_large_secondary =
                (a >= static_cast<int>(keep_ratio * static_cast<float>(best_area)));
            if (!is_main && !is_large_secondary)
                continue;
            keep_bin.setTo(255, labels == lb);
            ++kept;
        }

        cv::Mat cleaned = cv::Mat::zeros(roi_mask.size(), CV_8UC1);
        roi_mask.copyTo(cleaned, keep_bin);
        cleaned.copyTo(full(roi));

        printf("[offline] box%d: cc=%d kept=%d main_area=%d (drop small blobs in box)\n",
               i, n_labels - 1, kept, best_area);
    }
}

struct BottomLineParams
{
    int sample_step_px = 2;
    int median_k = 5;
    bool fit_straight = true;
    int fit_sample_num = 8;
};

void medianFilter1D(std::vector<int> &vals, int k)
{
    if (vals.empty())
        return;
    k = std::max(1, k);
    if ((k % 2) == 0)
        k += 1;
    const int r = k / 2;
    std::vector<int> src = vals;
    for (size_t i = 0; i < src.size(); ++i)
    {
        std::vector<int> win;
        win.reserve(static_cast<size_t>(k));
        for (int d = -r; d <= r; ++d)
        {
            int j = static_cast<int>(i) + d;
            if (j < 0)
                j = 0;
            if (j >= static_cast<int>(src.size()))
                j = static_cast<int>(src.size()) - 1;
            win.push_back(src[static_cast<size_t>(j)]);
        }
        std::nth_element(win.begin(), win.begin() + r, win.end());
        vals[i] = win[static_cast<size_t>(r)];
    }
}

bool extractBBoxBottomLine(
    const image_rect_t &box,
    int sample_num,
    std::vector<cv::Point> &bottom_line_px)
{
    bottom_line_px.clear();
    const int left = box.left;
    const int right = box.right;
    const int bottom = box.bottom;
    if (right - left < 1)
        return false;

    const int n = std::max(2, sample_num);
    bottom_line_px.reserve(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i)
    {
        const float t = static_cast<float>(i) / static_cast<float>(n - 1);
        const int x = static_cast<int>(std::round(left + t * (right - left)));
        bottom_line_px.emplace_back(x, bottom);
    }
    return bottom_line_px.size() >= 2;
}

// 最优下边缘：ROI 降噪 → 最大连通域 → 按列 max-y → 中值 → 可选 Huber 直线拟合
bool extractStableGlassBottomLineFromMask(
    const uint8_t *seg_mask,
    int width,
    int height,
    const image_rect_t &box,
    const BottomLineParams &params,
    std::vector<cv::Point> &bottom_line_px)
{
    bottom_line_px.clear();
    if (!seg_mask || width <= 1 || height <= 1)
        return false;

    const int left = std::max(0, std::min(box.left, width - 1));
    const int right = std::max(0, std::min(box.right, width - 1));
    const int top = std::max(0, std::min(box.top, height - 1));
    const int bottom = std::max(0, std::min(box.bottom, height - 1));
    const int roi_w = right - left + 1;
    const int roi_h = bottom - top + 1;
    if (roi_w < 3 || roi_h < 3)
        return false;

    cv::Mat full(height, width, CV_8UC1, const_cast<uint8_t *>(seg_mask));
    const cv::Rect roi(left, top, roi_w, roi_h);
    cv::Mat roi_mask;
    cv::threshold(full(roi), roi_mask, 0, 255, cv::THRESH_BINARY);

    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
    cv::morphologyEx(roi_mask, roi_mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(roi_mask, roi_mask, cv::MORPH_CLOSE, kernel);

    cv::Mat labels, stats, centroids;
    const int n_labels =
        cv::connectedComponentsWithStats(roi_mask, labels, stats, centroids, 8, CV_32S);
    if (n_labels <= 1)
        return false;

    int best_label = 1;
    int best_area = stats.at<int>(1, cv::CC_STAT_AREA);
    for (int lb = 2; lb < n_labels; ++lb)
    {
        const int a = stats.at<int>(lb, cv::CC_STAT_AREA);
        if (a > best_area)
        {
            best_area = a;
            best_label = lb;
        }
    }

    const double box_area = static_cast<double>(roi_w) * static_cast<double>(roi_h);
    const double fill_ratio = static_cast<double>(best_area) / (box_area + 1e-6);
    if (best_area < 80 || fill_ratio < 0.03)
    {
        printf("[offline] mask-bottom reject: area=%d fill=%.3f\n", best_area, fill_ratio);
        return false;
    }

    cv::Mat clean = cv::Mat::zeros(roi_mask.size(), CV_8UC1);
    clean.setTo(255, labels == best_label);

    const int step = std::max(1, params.sample_step_px);
    std::vector<int> xs;
    std::vector<int> ys;
    xs.reserve(static_cast<size_t>(roi_w / step + 2));
    ys.reserve(static_cast<size_t>(roi_w / step + 2));

    int expected_cols = 0;
    for (int x = 0; x < roi_w; x += step)
    {
        ++expected_cols;
        int found_y = -1;
        for (int y = roi_h - 1; y >= 0; --y)
        {
            if (clean.at<uint8_t>(y, x) > 0)
            {
                found_y = y;
                break;
            }
        }
        if (found_y < 0)
            continue;
        xs.push_back(left + x);
        ys.push_back(top + found_y);
    }

    const float hit_ratio =
        expected_cols > 0
            ? static_cast<float>(xs.size()) / static_cast<float>(expected_cols)
            : 0.0f;
    if (xs.size() < 2 || hit_ratio < 0.35f)
    {
        printf("[offline] mask-bottom reject: hits=%zu/%d ratio=%.2f\n",
               xs.size(), expected_cols, hit_ratio);
        return false;
    }

    medianFilter1D(ys, std::min(std::max(1, params.median_k), 7));

    std::vector<cv::Point> raw_line;
    raw_line.reserve(xs.size());
    int y_min = ys.front();
    int y_max = ys.front();
    int stick_cnt = 0;
    for (size_t i = 0; i < xs.size(); ++i)
    {
        raw_line.emplace_back(xs[i], ys[i]);
        y_min = std::min(y_min, ys[i]);
        y_max = std::max(y_max, ys[i]);
        if (ys[i] >= bottom - 1)
            ++stick_cnt;
    }
    const float stick_ratio =
        static_cast<float>(stick_cnt) / static_cast<float>(raw_line.size());

    if (stick_ratio > 0.90f && (y_max - y_min) <= 2)
    {
        printf("[offline] mask-bottom reject: stick=%.2f y_span=%d\n",
               stick_ratio, y_max - y_min);
        return false;
    }

    if (params.fit_straight && raw_line.size() >= 3)
    {
        std::vector<cv::Point2f> pts;
        pts.reserve(raw_line.size());
        for (const auto &p : raw_line)
            pts.emplace_back(static_cast<float>(p.x), static_cast<float>(p.y));

        cv::Vec4f line;
        cv::fitLine(pts, line, cv::DIST_HUBER, 0, 0.01, 0.01);
        const float vx = line[0];
        const float vy = line[1];
        const float x0 = line[2];
        const float y0 = line[3];

        if (std::fabs(vx) > 1e-6f)
        {
            const float x0f = static_cast<float>(xs.front());
            const float x1f = static_cast<float>(xs.back());
            const int n = std::max(2, params.fit_sample_num);
            bottom_line_px.reserve(static_cast<size_t>(n));
            for (int i = 0; i < n; ++i)
            {
                const float t = static_cast<float>(i) / static_cast<float>(n - 1);
                const float x = x0f + t * (x1f - x0f);
                const float y = y0 + (x - x0) * (vy / vx);
                int xi = static_cast<int>(std::round(x));
                int yi = static_cast<int>(std::round(y));
                xi = std::max(0, std::min(xi, width - 1));
                yi = std::max(0, std::min(yi, height - 1));
                bottom_line_px.emplace_back(xi, yi);
            }
            printf("[offline] bottom-line(col-maxy): raw=%zu fit=%zu y=[%d,%d] stick=%.2f hit=%.2f slope=%.3f\n",
                   raw_line.size(), bottom_line_px.size(), y_min, y_max, stick_ratio, hit_ratio,
                   vy / vx);
            return bottom_line_px.size() >= 2;
        }
    }

    bottom_line_px = std::move(raw_line);
    printf("[offline] bottom-line(col-maxy): pts=%zu y=[%d,%d] stick=%.2f hit=%.2f (no fit)\n",
           bottom_line_px.size(), y_min, y_max, stick_ratio, hit_ratio);
    return bottom_line_px.size() >= 2;
}

void drawPolylineRgb(
    image_buffer_t &src_image,
    const std::vector<cv::Point> &line,
    const unsigned char color[3],
    int thickness)
{
    if (line.size() < 2 || !src_image.virt_addr)
        return;

    cv::Mat rgb(src_image.height, src_image.width, CV_8UC3, src_image.virt_addr);
    const cv::Scalar sc(color[0], color[1], color[2]);
    for (size_t i = 1; i < line.size(); ++i)
        cv::line(rgb, line[i - 1], line[i], sc, thickness, cv::LINE_AA);
}

// 误检过滤 → col-maxy 下边缘 → 画下边缘线 + 目标框（不再画整块 mark）
void drawMaskAndBoxes(
    image_buffer_t &src_image,
    object_detect_result_list &od_results,
    const BottomLineParams &bl_params)
{
    const int width = src_image.width;
    const int height = src_image.height;
    if (!src_image.virt_addr || width <= 0 || height <= 0)
        return;

    uint8_t *seg_mask = nullptr;
    if (od_results.count >= 1 && od_results.results_seg[0].seg_mask)
    {
        seg_mask = od_results.results_seg[0].seg_mask;
        filterSmallMarkBlobsInBoxes(seg_mask, width, height, od_results);
    }

    // 下边缘线颜色（亮青），目标框仍用红色
    const unsigned char bottom_color[3] = {0, 255, 255};

    char text[256];
    for (int i = 0; i < od_results.count; i++)
    {
        object_detect_result *det = &od_results.results[i];
        printf("%s @ (%d %d %d %d) %.3f\n",
               coco_cls_to_name(det->cls_id),
               det->box.left, det->box.top,
               det->box.right, det->box.bottom,
               det->prop);

        std::vector<cv::Point> bottom_line;
        bool ok = false;
        if (seg_mask)
        {
            ok = extractStableGlassBottomLineFromMask(
                seg_mask, width, height, det->box, bl_params, bottom_line);
        }
        if (!ok)
        {
            extractBBoxBottomLine(det->box, bl_params.fit_sample_num, bottom_line);
            printf("[offline] box%d: fallback bbox bottom line, pts=%zu\n",
                   i, bottom_line.size());
        }

        drawPolylineRgb(src_image, bottom_line, bottom_color, 3);

        const int x1 = det->box.left;
        const int y1 = det->box.top;
        const int x2 = det->box.right;
        const int y2 = det->box.bottom;
        draw_rectangle(&src_image, x1, y1, x2 - x1, y2 - y1, COLOR_RED, 3);
        std::snprintf(text, sizeof(text), "%s %.1f%%",
                      coco_cls_to_name(det->cls_id), det->prop * 100.f);
        draw_text(&src_image, text, x1, y1 - 16, COLOR_BLUE, 10);
    }

    if (seg_mask)
    {
        free(seg_mask);
        od_results.results_seg[0].seg_mask = nullptr;
    }
}

bool loadImageRgb(const std::string &path, image_buffer_t &rgb_buf)
{
    memset(&rgb_buf, 0, sizeof(rgb_buf));

    const int ret = read_image(path.c_str(), &rgb_buf);
    if (ret == 0 && rgb_buf.virt_addr != nullptr &&
        rgb_buf.width > 0 && rgb_buf.height > 0)
        return true;

    // fallback: OpenCV → RGB buffer
    cv::Mat bgr = cv::imread(path, cv::IMREAD_COLOR);
    if (bgr.empty())
        bgr = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (bgr.empty())
        return false;

    if (bgr.channels() == 4)
        cv::cvtColor(bgr, bgr, cv::COLOR_BGRA2BGR);
    else if (bgr.channels() == 1)
        cv::cvtColor(bgr, bgr, cv::COLOR_GRAY2BGR);

    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    if (!rgb.isContinuous())
        rgb = rgb.clone();

    const size_t nbytes = rgb.total() * rgb.elemSize();
    rgb_buf.virt_addr = (unsigned char *)malloc(nbytes);
    if (!rgb_buf.virt_addr)
        return false;
    memcpy(rgb_buf.virt_addr, rgb.data, nbytes);
    rgb_buf.width = rgb.cols;
    rgb_buf.height = rgb.rows;
    rgb_buf.format = IMAGE_FORMAT_RGB888;
    rgb_buf.size = static_cast<int>(nbytes);
    return true;
}

bool saveVisImage(const std::string &path, image_buffer_t &rgb)
{
    if (!rgb.virt_addr || rgb.width <= 0 || rgb.height <= 0)
        return false;

    if (write_image(path.c_str(), &rgb) == 0)
        return true;

    cv::Mat rgb_mat(rgb.height, rgb.width, CV_8UC3, rgb.virt_addr);
    cv::Mat bgr;
    cv::cvtColor(rgb_mat, bgr, cv::COLOR_RGB2BGR);
    return cv::imwrite(path, bgr);
}

} // namespace

int main(int argc, char **argv)
{
    const char *cfg_path = "./config/cfg.txt";
    if (argc >= 2)
        cfg_path = argv[1];

    auto kv = loadKvConfig(cfg_path);
    const std::string model_path =
        kv.count("model_path") ? kv["model_path"]
                               : "./model/glassobstacle-seg_v001_date_20261120_yolov8s_p0.85-r0.83-map0.76_release-20261123.rknn";
    const std::string input_dir =
        kv.count("input_images_dir") ? kv["input_images_dir"]
                                     : "/home/robot/share/AI_Program/glassobstacleOfflineVis/images_in";
    const std::string output_dir =
        kv.count("output_images_dir") ? kv["output_images_dir"]
                                      : "/home/robot/share/AI_Program/glassobstacleOfflineVis/images_out";

    auto get_int = [&](const char *key, int defv) -> int {
        if (!kv.count(key))
            return defv;
        return std::atoi(kv[key].c_str());
    };
    auto get_bool = [&](const char *key, bool defv) -> bool {
        if (!kv.count(key))
            return defv;
        const std::string v = toLower(kv[key]);
        return !(v == "0" || v == "false" || v == "no");
    };

    BottomLineParams bl_params;
    bl_params.sample_step_px = get_int("bottom_line_sample_step_px", 2);
    bl_params.median_k = get_int("bottom_line_median_k", 5);
    bl_params.fit_straight = get_bool("bottom_line_fit_straight", true);
    bl_params.fit_sample_num = get_int("bottom_line_fit_sample_num", 8);

    printf("[offline] cfg=%s\n", cfg_path);
    printf("[offline] model=%s\n", model_path.c_str());
    printf("[offline] input_dir=%s\n", input_dir.c_str());
    printf("[offline] output_dir=%s\n", output_dir.c_str());
    printf("[offline] decode=examples/yolov8_seg_glassobstacle (PROTO=%dx%d, BOX_THRESH=%.2f)\n",
           PROTO_WEIGHT, PROTO_HEIGHT, BOX_THRESH);
    printf("[offline] bottom-line(col-maxy): step=%d median_k=%d fit=%d samples=%d\n",
           bl_params.sample_step_px, bl_params.median_k,
           bl_params.fit_straight ? 1 : 0, bl_params.fit_sample_num);

    if (!makeDirs(output_dir))
    {
        printf("[offline] create output_dir failed: %s\n", output_dir.c_str());
        return -1;
    }

    init_post_process();

    rknn_app_context_t rknn_app_ctx;
    memset(&rknn_app_ctx, 0, sizeof(rknn_app_ctx));
    int ret = init_yolov8_seg_model(model_path.c_str(), &rknn_app_ctx);
    if (ret != 0)
    {
        printf("[offline] init_yolov8_seg_model fail ret=%d model=%s\n",
               ret, model_path.c_str());
        deinit_post_process();
        return -1;
    }

    auto images = listImages(input_dir);
    if (images.empty())
    {
        printf("[offline] no images in %s\n", input_dir.c_str());
        release_yolov8_seg_model(&rknn_app_ctx);
        deinit_post_process();
        return -1;
    }
    printf("[offline] found %zu images\n", images.size());

    int ok_cnt = 0;
    for (size_t idx = 0; idx < images.size(); ++idx)
    {
        const std::string &img_path = images[idx];
        printf("\n[offline] (%zu/%zu) %s\n", idx + 1, images.size(), img_path.c_str());

        image_buffer_t src_image;
        if (!loadImageRgb(img_path, src_image))
        {
            printf("[offline] read fail: %s\n", img_path.c_str());
            continue;
        }
        printf("[offline] loaded %dx%d\n", src_image.width, src_image.height);

        object_detect_result_list od_results;
        memset(&od_results, 0, sizeof(od_results));
        ret = inference_yolov8_seg_model(&rknn_app_ctx, &src_image, &od_results);
        if (ret != 0)
        {
            printf("[offline] infer fail ret=%d\n", ret);
            if (src_image.virt_addr)
                free(src_image.virt_addr);
            continue;
        }

        printf("[offline] det_count=%d\n", od_results.count);
        drawMaskAndBoxes(src_image, od_results, bl_params);

        const std::string out_path =
            output_dir + "/" + basenameNoExt(img_path) + "_vis.jpg";
        if (!saveVisImage(out_path, src_image))
        {
            printf("[offline] save fail: %s\n", out_path.c_str());
            if (src_image.virt_addr)
                free(src_image.virt_addr);
            continue;
        }
        printf("[offline] saved: %s\n", out_path.c_str());
        ++ok_cnt;

        if (src_image.virt_addr)
            free(src_image.virt_addr);
    }

    release_yolov8_seg_model(&rknn_app_ctx);
    deinit_post_process();
    printf("\n[offline] done, saved %d / %zu\n", ok_cnt, images.size());
    return ok_cnt > 0 ? 0 : -1;
}

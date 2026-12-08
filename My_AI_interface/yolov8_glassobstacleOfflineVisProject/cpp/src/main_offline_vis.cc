/**
 * 玻璃障碍物离线可视化
 * - 批量读取板端指定目录图片
 * - 推理 / mark 解码对齐 examples/yolov8_seg_glassobstacle
 * - 每个目标框内只保留主 mark，过滤其余小误检块
 * - 按 example 方式叠加 mark + 画目标框，保存结果
 */

#include <algorithm>
#include <cctype>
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

// 与 examples/yolov8_seg_glassobstacle/cpp/main.cc 一致
unsigned char class_colors[N_CLASS_COLORS][3] = {
    {255, 56, 56},
    {255, 157, 151},
    {255, 112, 31},
    {255, 178, 29},
    {207, 210, 49},
    {72, 249, 10},
    {146, 204, 23},
    {61, 219, 134},
    {26, 147, 52},
    {0, 212, 187},
    {44, 153, 168},
    {0, 194, 255},
    {52, 69, 147},
    {100, 115, 255},
    {0, 24, 236},
    {132, 56, 255},
    {82, 0, 133},
    {203, 56, 255},
    {255, 149, 200},
    {255, 55, 199},
};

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

// 对齐 example main.cc：像素级叠加合并 mask，再画检测框
void drawMaskAndBoxes(image_buffer_t &src_image, object_detect_result_list &od_results)
{
    const int width = src_image.width;
    const int height = src_image.height;
    char *ori_img = (char *)src_image.virt_addr;
    if (!ori_img || width <= 0 || height <= 0)
        return;

    // example: 合并 mask 存在 results_seg[0]
    if (od_results.count >= 1 && od_results.results_seg[0].seg_mask)
    {
        uint8_t *seg_mask = od_results.results_seg[0].seg_mask;

        // 框内主 mark 保留，其余小误检块清掉
        filterSmallMarkBlobsInBoxes(seg_mask, width, height, od_results);

        const float alpha = 0.5f;
        for (int j = 0; j < height; j++)
        {
            for (int k = 0; k < width; k++)
            {
                const int pixel_offset = 3 * (j * width + k);
                const uint8_t mid = seg_mask[j * width + k];
                if (mid == 0)
                    continue;
                const unsigned char *c = class_colors[mid % N_CLASS_COLORS];
                ori_img[pixel_offset + 0] = (unsigned char)clamp(
                    c[0] * (1 - alpha) + ori_img[pixel_offset + 0] * alpha, 0, 255);
                ori_img[pixel_offset + 1] = (unsigned char)clamp(
                    c[1] * (1 - alpha) + ori_img[pixel_offset + 1] * alpha, 0, 255);
                ori_img[pixel_offset + 2] = (unsigned char)clamp(
                    c[2] * (1 - alpha) + ori_img[pixel_offset + 2] * alpha, 0, 255);
            }
        }
        free(seg_mask);
        od_results.results_seg[0].seg_mask = nullptr;
    }

    char text[256];
    for (int i = 0; i < od_results.count; i++)
    {
        object_detect_result *det = &od_results.results[i];
        printf("%s @ (%d %d %d %d) %.3f\n",
               coco_cls_to_name(det->cls_id),
               det->box.left, det->box.top,
               det->box.right, det->box.bottom,
               det->prop);

        const int x1 = det->box.left;
        const int y1 = det->box.top;
        const int x2 = det->box.right;
        const int y2 = det->box.bottom;

        draw_rectangle(&src_image, x1, y1, x2 - x1, y2 - y1, COLOR_RED, 3);
        std::snprintf(text, sizeof(text), "%s %.1f%%",
                      coco_cls_to_name(det->cls_id), det->prop * 100.f);
        draw_text(&src_image, text, x1, y1 - 16, COLOR_BLUE, 10);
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

    printf("[offline] cfg=%s\n", cfg_path);
    printf("[offline] model=%s\n", model_path.c_str());
    printf("[offline] input_dir=%s\n", input_dir.c_str());
    printf("[offline] output_dir=%s\n", output_dir.c_str());
    printf("[offline] decode=examples/yolov8_seg_glassobstacle (PROTO=%dx%d, BOX_THRESH=%.2f)\n",
           PROTO_WEIGHT, PROTO_HEIGHT, BOX_THRESH);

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
        drawMaskAndBoxes(src_image, od_results);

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

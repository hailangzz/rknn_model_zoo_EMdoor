/**
 * 玻璃障碍物离线可视化工具
 * - 读取 cfg 中 input_images_dir 下图片
 * - 使用与玻璃工程相同的 RKNN 分割模型推理
 * - 在图上绘制检测框 + mark 轮廓
 * - 保存到 output_images_dir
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

#include "image_utils.h"
#include "yolov8_detect.h"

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

void drawDetections(
    cv::Mat &bgr,
    object_detect_result_list &od_results,
    float score_threshold)
{
    if (!od_results.results || od_results.count <= 0)
        return;

    const int w = bgr.cols;
    const int h = bgr.rows;
    const cv::Scalar mark_color(0, 0, 255);
    const cv::Scalar box_color(0, 255, 0);

    for (int i = 0; i < od_results.count; ++i)
    {
        object_detect_result *det = &od_results.results[i];
        if (det->prop < score_threshold)
            continue;

        // ---- mark：对齐 Carpet（提取 → 过滤 → 平滑 → 绘制）----
        if (od_results.results_seg)
        {
            object_segment_result *seg = &od_results.results_seg[i];
            if (seg && seg->seg_mask)
            {
                std::vector<std::vector<cv::Point>> contours;
                std::vector<std::vector<cv::Point>> contours_filtered;
                std::vector<std::vector<cv::Point>> contours_smoothed;

                extract_seg_mask_contours(seg, w, h, contours);
                filter_mask_contours(contours, contours_filtered);

                contours_smoothed.resize(contours_filtered.size());
                for (size_t j = 0; j < contours_filtered.size(); ++j)
                {
                    smoothContourOuterOnly(
                        contours_filtered[j],
                        contours_smoothed[j]);
                }

                if (!contours_smoothed.empty())
                {
                    // 半透明填充 + 轮廓线（便于看 mark 区域）
                    cv::Mat overlay = bgr.clone();
                    cv::fillPoly(overlay, contours_smoothed, mark_color);
                    cv::addWeighted(overlay, 0.35, bgr, 0.65, 0, bgr);
                    cv::drawContours(bgr, contours_smoothed, -1, mark_color, 2);
                }
            }
        }

        // ---- 目标框 ----
        cv::rectangle(
            bgr,
            cv::Point(det->box.left, det->box.top),
            cv::Point(det->box.right, det->box.bottom),
            box_color,
            2);

        char text[64];
        std::snprintf(text, sizeof(text), "glass %.2f", det->prop);
        const int ty = std::max(0, det->box.top - 6);
        cv::putText(
            bgr,
            text,
            cv::Point(det->box.left, ty),
            cv::FONT_HERSHEY_SIMPLEX,
            0.6,
            box_color,
            2);
    }
}

void freeOdSegMasks(object_detect_result_list &od_results)
{
    if (!od_results.results_seg)
        return;
    for (int i = 0; i < od_results.count; ++i)
    {
        if (od_results.results_seg[i].seg_mask)
        {
            free(od_results.results_seg[i].seg_mask);
            od_results.results_seg[i].seg_mask = nullptr;
        }
    }
}

// 采集侧多用 write_image(turbojpeg RGB)；板端 OpenCV 常缺 JPEG 解码。
// 优先 read_image，失败再退回 cv::imread。
bool loadImagePair(
    const std::string &path,
    cv::Mat &bgr_out,
    image_buffer_t &rgb_buf)
{
    memset(&rgb_buf, 0, sizeof(rgb_buf));
    bgr_out.release();

    const int ret = read_image(path.c_str(), &rgb_buf);
    if (ret == 0 && rgb_buf.virt_addr != nullptr &&
        rgb_buf.width > 0 && rgb_buf.height > 0)
    {
        cv::Mat rgb(rgb_buf.height, rgb_buf.width, CV_8UC3, rgb_buf.virt_addr);
        cv::cvtColor(rgb, bgr_out, cv::COLOR_RGB2BGR);
        if (!bgr_out.empty())
            return true;

        free(rgb_buf.virt_addr);
        memset(&rgb_buf, 0, sizeof(rgb_buf));
    }

    // fallback: OpenCV
    bgr_out = cv::imread(path, cv::IMREAD_COLOR);
    if (bgr_out.empty())
        bgr_out = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (bgr_out.empty())
        return false;

    if (bgr_out.channels() == 4)
        cv::cvtColor(bgr_out, bgr_out, cv::COLOR_BGRA2BGR);
    else if (bgr_out.channels() == 1)
        cv::cvtColor(bgr_out, bgr_out, cv::COLOR_GRAY2BGR);

    cv::Mat rgb;
    cv::cvtColor(bgr_out, rgb, cv::COLOR_BGR2RGB);
    if (!rgb.isContinuous())
        rgb = rgb.clone();

    const size_t nbytes = rgb.total() * rgb.elemSize();
    rgb_buf.virt_addr = (unsigned char *)malloc(nbytes);
    if (!rgb_buf.virt_addr)
    {
        bgr_out.release();
        return false;
    }
    memcpy(rgb_buf.virt_addr, rgb.data, nbytes);
    rgb_buf.width = rgb.cols;
    rgb_buf.height = rgb.rows;
    rgb_buf.format = IMAGE_FORMAT_RGB888;
    rgb_buf.size = static_cast<int>(nbytes);
    return true;
}

bool saveVisImage(const std::string &path, const cv::Mat &bgr)
{
    if (bgr.empty())
        return false;

    // 优先 write_image（与采集侧一致，不依赖 OpenCV JPEG）
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    if (!rgb.isContinuous())
        rgb = rgb.clone();

    image_buffer_t buf;
    memset(&buf, 0, sizeof(buf));
    buf.width = rgb.cols;
    buf.height = rgb.rows;
    buf.format = IMAGE_FORMAT_RGB888;
    buf.size = static_cast<int>(rgb.total() * rgb.elemSize());
    buf.virt_addr = rgb.data;

    if (write_image(path.c_str(), &buf) == 0)
        return true;

    return cv::imwrite(path, bgr);
}

} // namespace

int main(int argc, char **argv)
{
    const char *cfg_path = "./config/cfg.txt";
    if (argc >= 2)
        cfg_path = argv[1];

    auto kv = loadKvConfig(cfg_path);
    const std::string input_dir =
        kv.count("input_images_dir") ? kv["input_images_dir"]
                                     : "/home/robot/share/AI_Program/glassobstacleOfflineVis/images_in";
    const std::string output_dir =
        kv.count("output_images_dir") ? kv["output_images_dir"]
                                      : "/home/robot/share/AI_Program/glassobstacleOfflineVis/images_out";
    ConfigInfo config = readConfig(cfg_path);
    printf("[offline] cfg=%s\n", cfg_path);
    printf("[offline] model=%s\n", config.model_path.c_str());
    printf("[offline] input_dir=%s\n", input_dir.c_str());
    printf("[offline] output_dir=%s\n", output_dir.c_str());
    printf("[offline] score_threshold=%.3f (mark: Carpet-like extract/filter/smooth)\n",
           config.score_threshold);

    if (!makeDirs(output_dir))
    {
        printf("[offline] create output_dir failed: %s\n", output_dir.c_str());
        return -1;
    }

    init_post_process();
    Detector detector(config);

    auto images = listImages(input_dir);
    if (images.empty())
    {
        printf("[offline] no images in %s\n", input_dir.c_str());
        deinit_post_process();
        return -1;
    }
    printf("[offline] found %zu images\n", images.size());

    int ok_cnt = 0;
    for (size_t idx = 0; idx < images.size(); ++idx)
    {
        const std::string &img_path = images[idx];
        printf("\n[offline] (%zu/%zu) %s\n", idx + 1, images.size(), img_path.c_str());

        cv::Mat bgr;
        image_buffer_t src_image;
        if (!loadImagePair(img_path, bgr, src_image))
        {
            printf("[offline] read fail: %s\n", img_path.c_str());
            continue;
        }
        printf("[offline] loaded %dx%d\n", src_image.width, src_image.height);

        object_detect_result_list od_results;
        memset(&od_results, 0, sizeof(od_results));
        const int ret = detector.inference_yolov8_model(&src_image, &od_results);
        if (ret != 0)
        {
            printf("[offline] infer fail ret=%d\n", ret);
            if (src_image.virt_addr)
                free(src_image.virt_addr);
            continue;
        }

        printf("[offline] det_count=%d\n", od_results.count);
        drawDetections(bgr, od_results, config.score_threshold);
        freeOdSegMasks(od_results);

        const std::string out_path =
            output_dir + "/" + basenameNoExt(img_path) + "_vis.jpg";
        if (!saveVisImage(out_path, bgr))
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

    deinit_post_process();
    printf("\n[offline] done, saved %d / %zu\n", ok_cnt, images.size());
    return ok_cnt > 0 ? 0 : -1;
}

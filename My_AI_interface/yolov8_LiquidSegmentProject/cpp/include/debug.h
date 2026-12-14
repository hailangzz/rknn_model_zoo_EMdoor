#pragma once

#include <string>


#ifndef AI_DETECT_VERBOSE
#define AI_DETECT_LOG(...) ((void)0)
#else
#define AI_DETECT_LOG(...) printf(__VA_ARGS__)
#endif

#ifndef AI_SEG_MASK_DEBUG
#define AI_SEG_MASK_PRINTF(...) ((void)0)
#else
#define AI_SEG_MASK_PRINTF(...) printf(__VA_ARGS__)
#endif
#include <opencv2/opencv.hpp>
#include <sys/stat.h>
#include <iostream>
#include <iomanip>
#include <atomic>
#include <chrono>

#include "image_utils.h"

#include <mutex>

class Debug {
public:
    Debug(const std::string& debug_image_save_path, bool is_save_debug_image = false,int fps_limit=5);

    // 保存图像（检测到目标时调用）
    void saveIfDetected(const cv::Mat& image, const std::string& tag = "");


    // 存储空间管理 / 按日期清理（与 Carpet/Wire 对齐）
    void removeExpiredDirectories(const std::string &root_path);
    bool checkRootDiskSpace();
    void setSaveDebugImages(bool enable);

    // 运行时更新存图帧率上限 / 存图根目录（热加载 cfg 时调用）
    void setFpsLimit(int fps_limit);
    void setDebugImageSavePath(const std::string &path);

private:

    int keep_days_ = 5;
    std::string getCurrentDate();
    bool createDirectoryRecursive(const std::string &path);
    bool removeDirectoryRecursive(const std::string &path);
    std::string generateFileName(const std::string& tag);

    std::mutex mutex_;
    std::string debug_image_save_path_;
    // 监控线程(热加载/磁盘检查)写、推理线程读，必须为原子
    std::atomic<bool> is_save_debug_image_{false};

    int fps_limit_ = 5;      //每秒图像存储帧数
    std::atomic<int64_t> last_save_time_ms_{0};
    std::atomic<int> save_interval_ms_{200}; // 默认 5 FPS（每秒存储5帧）
};

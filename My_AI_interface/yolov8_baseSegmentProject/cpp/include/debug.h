#pragma once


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
#include <string>
#include <opencv2/opencv.hpp>
#include <sys/stat.h>
#include <unistd.h>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <iostream>

#include <mutex>

class Debug {
public:
    Debug(const std::string& debug_image_save_path, bool is_save_debug_image = false);

    // 保存图像（检测到目标时调用）
    void saveIfDetected(const cv::Mat& image, const std::string& tag = "");


    // 存储空间管理 / 按日期清理（与 Carpet/Wire 对齐）
    void removeExpiredDirectories(const std::string &root_path);
    bool checkRootDiskSpace();
    void setSaveDebugImages(bool enable);

private:

    int keep_days_ = 5;
    std::string getCurrentDate();
    bool createDirectoryRecursive(const std::string &path);
    bool removeDirectoryRecursive(const std::string &path);
    std::string generateFileName(const std::string& tag);

    std::mutex mutex_;
    std::string debug_image_save_path_;
    bool is_save_debug_image_=false;
};

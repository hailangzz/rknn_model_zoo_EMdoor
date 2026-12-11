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

private:
    std::string generateFileName(const std::string& tag);

    std::mutex mutex_;
    std::string debug_image_save_path_;
    bool is_save_debug_image_=false;
};
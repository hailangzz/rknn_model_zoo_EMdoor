#include "debug.h"
#include <errno.h>
#include <sys/statvfs.h>
#include <functional>
#include <cctype>
#include <dirent.h>
#include <opencv2/opencv.hpp>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <iostream>
#include <sstream>
#include <iomanip>
// #include "utils.hpp"
#include "logs.h"


// #if ANDROID_ENV
//     #include <android/log.h>
//     #define LOG_TAG "HandDetectDebug"
//     #define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
//     #define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)
// #else
//     #define LOGI(msg) std::cout << "[INFO] " << msg << std::endl
//     #define LOGE(msg) std::cerr << "[ERROR] " << msg << std::endl

// #endif


// --------------------- 工具：递归创建目录 ---------------------
static bool makeDirsRecursive(const std::string& path)
{
    if (path.empty()) return false;
    if (access(path.c_str(), F_OK) == 0) return true;  // 已经存在

    std::string sub;
    for (size_t i = 1; i < path.size(); ++i)
    {
        if (path[i] == '/')
        {
            sub = path.substr(0, i);
            if (!sub.empty() && access(sub.c_str(), F_OK) != 0)
            {
                if (mkdir(sub.c_str(), 0755) != 0)
                {
                     LOGE("[Debug] Cannot create dir:");
                    return false;
                }
            }
        }
    }

    // 创建最后一级
    if (access(path.c_str(), F_OK) != 0)
    {
        if (mkdir(path.c_str(), 0755) != 0)
        {
            return false;
        }
    }
    LOGI("[Debug] Directory exists or created: %s", path.c_str());
    // LOGI("[Debug] Directory exists or created: " << path.c_str());
    return true;
}

// --------------------- 构造函数 ---------------------
DebugNv21Saver::DebugNv21Saver(const std::string& save_dir)
        : save_dir_(save_dir), frame_count_(0)
{
    
    checkRootDiskSpace();
    removeExpiredDirectories(save_dir_);
if (!ensureDirectory(save_dir_)) {
        std::cerr << "[Debug] Warning: cannot create directory: " << save_dir_ << std::endl;
        LOGI("[Debug] Warning: cannot create directory: " );
    }
}

// --------------------- 目录检查 ---------------------
bool DebugNv21Saver::ensureDirectory(const std::string& dir)
{
    return makeDirsRecursive(dir);
}

// --------------------- 文件名生成 ---------------------
std::string DebugNv21Saver::generateFileName()
{
    std::ostringstream oss;
    // oss << save_dir_
    //     << "/rgb_"
    //     << std::setw(5) << std::setfill('0') << frame_count_
    //     << ".jpg";            // 存储手势检测，结果图片存储路径；

    oss << save_dir_<< "/hand_detect_result.jpg"; // 写死手势检测图片存储名称；

    frame_count_++;
    return oss.str();
}

// --------------------- NV21 → JPG 保存函数 ---------------------
void DebugNv21Saver::saveRgbFrame(const AndroidImageNV21& img)
{
    std::lock_guard<std::mutex> lock(save_mutex_);

    int w = img.image_width;
    int h = img.image_height;

    // -------- 参数校验（关键）--------
    if (!img.image_input_nv21 ||
        w <= 0 || h <= 0 ||
        (w % 2 != 0) || (h % 2 != 0)) {
        LOGE("[Debug] Invalid NV21 input");
        return;
    }

    try {
        // NV21 = Y + VU → 高度 = h * 3 / 2
        cv::Mat yuv(h + h / 2, w, CV_8UC1, img.image_input_nv21);

        if (yuv.empty()) {
            LOGE("[Debug] YUV Mat empty");
            return;
        }

        cv::Mat rgb;
        cv::cvtColor(yuv, rgb, cv::COLOR_YUV2BGR_NV21);

        if (rgb.empty() || rgb.channels() != 3) {
            LOGE("[Debug] cvtColor failed");
            return;
        }

        std::string filename = generateFileName();

        if (!cv::imwrite(filename, rgb)) {
            LOGE("[Debug] imwrite failed: %s", filename.c_str());
            // LOGE("[Debug] imwrite failed: " << filename.c_str());
            return;
        }

        LOGI("[Debug] Saved RGB frame: %s", filename.c_str());
        // LOGI("[Debug] Saved RGB frame: " << filename.c_str());
    }
    catch (const cv::Exception& e) {
        LOGE("[Debug] OpenCV exception: %s", e.what());
        // LOGE("[Debug] OpenCV exception: " << e.what());
        
    }
    catch (const std::exception& e) {
        LOGE("[Debug] std exception: %s", e.what());
        // LOGE("[Debug] std exception: " << e.what());
    }
    catch (...) {
        LOGE("[Debug] Unknown exception in saveRgbFrame");
    }
}

void DebugNv21Saver::saveRgbFrameDetect(image_buffer_t* img, std::vector<object_detect_result>& results)
{

    if (!img || !img->virt_addr) {
        std::cerr << "[Error] saveRgbFrameDetect: invalid image buffer!" << std::endl;
        return;
    }

    std::lock_guard<std::mutex> lock(save_mutex_);

    // 获取图像宽高
    int img_w = img->width;
    int img_h = img->height;

    try {

        char text[256];
        // 遍历检测结果
        for (size_t i = 0; i < results.size(); ++i) {
            const object_detect_result& obj = results[i];

            // 打印检测信息
            std::cout << "Box " << i
                      << ": prop=" << obj.prop
                      << " cls_id=" << obj.cls_id
                      << " left=" << obj.box.left
                      << " top=" << obj.box.top
                      << " right=" << obj.box.right
                      << " bottom=" << obj.box.bottom
                      << std::endl;

            // 安全校验坐标
            int x1 = std::max(0, obj.box.left);
            int y1 = std::max(0, obj.box.top);
            int x2 = std::min(img_w, obj.box.right);
            int y2 = std::min(img_h, obj.box.bottom);

            if (x2 <= x1 || y2 <= y1) {
                continue; // 坐标无效，跳过
            }

            
            // 绘制矩形框
            draw_rectangle(img, x1, y1, x2 - x1, y2 - y1, COLOR_BLUE, 3);
            sprintf(text, "%s %.1f%%", coco_cls_to_name(obj.cls_id), obj.prop * 100);
            draw_text(img, text, x1, y1 - 20, COLOR_RED, 10);



            // 可选：绘制类别和概率
            /*
            char text[64];
            snprintf(text, sizeof(text), "cls:%d prop:%.2f", obj.cls_id, obj.prop);
            draw_text(img, x1, std::max(0, y1 - 5), text, COLOR_RED);
            */
        }
        std::string filename = generateFileName();
        write_image(filename.c_str(), img);

    } catch (const std::exception& e) {
        std::cerr << "[Error] saveRgbFrameDetect exception: " << e.what() << std::endl;
    } catch (...) {
        std::cerr << "[Error] saveRgbFrameDetect unknown exception" << std::endl;
    }
}


void DebugNv21Saver::drawPalmBoxes(cv::Mat& image, const std::vector<object_detect_result>& boxes) {
    const int img_w = image.cols;
    const int img_h = image.rows;

    for (const auto& obj : boxes) {

        // 获取框坐标
        int x1 = std::max(0, obj.box.left);
        int y1 = std::max(0, obj.box.top);
        int x2 = std::min(img_w, obj.box.right);
        int y2 = std::min(img_h, obj.box.bottom);

        std::cout << " x1=" << x1 
                  << " y1=" << y1
                  << " x1=" << x1
                  << " y2=" << y2
                  << std::endl;

        // 安全校验
        if (x2 <= x1 || y2 <= y1) {
            continue;
        }

        cv::Rect rect(x1, y1, x2 - x1, y2 - y1);

        // 绘制矩形框
        cv::rectangle(image, rect, cv::Scalar(0, 255, 0), 2);

        // // 绘制置信度和类别
        // std::ostringstream ss;
        // ss << "cls:" << obj.cls_id 
        //    << " prop:" << std::fixed << std::setprecision(2) << obj.prop;
        
        

        // cv::putText(image, ss.str(), cv::Point(x1, std::max(0, y1 - 5)),
        //             cv::FONT_HERSHEY_SIMPLEX, 0.5,
        //             cv::Scalar(255, 0, 0), 1);
        cv::putText(image, "hand", cv::Point(x1, std::max(0, y1 - 5)),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5,
                    cv::Scalar(255, 0, 0), 1);


        // 可选：绘制相机坐标
        /*
        std::ostringstream ss_cam;
        ss_cam << "cam:(" 
               << obj.camera_coordinates.x << "," 
               << obj.camera_coordinates.y << "," 
               << obj.camera_coordinates.z << ")";
        cv::putText(image, ss_cam.str(), cv::Point(x1, std::max(0, y2 + 15)),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5,
                    cv::Scalar(0, 0, 255), 1);
        */
    }
}

cv::Mat DebugNv21Saver::plotDetectBoxsMat(cv::Mat & image_mat,
                                          const std::vector<object_detect_result>& boxes)
{
    cv::Mat image = image_mat;

    // 打印结果
    for (size_t i = 0; i < boxes.size(); i++) {
        const object_detect_result& obj = boxes[i];

        std::cout << "Box " << i 
                  << ": prop=" << obj.prop
                  << " cls_id=" << obj.cls_id
                  << " left=" << obj.box.left
                  << " top=" << obj.box.top
                  << " right=" << obj.box.right
                  << " bottom=" << obj.box.bottom
                  << std::endl;

        // // 如果需要打印相机坐标
        // std::cout << "Camera Coordinates: "
        //           << "x=" << obj.camera_coordinates.x
        //           << " y=" << obj.camera_coordinates.y
        //           << " z=" << obj.camera_coordinates.z
        //           << std::endl;

        std::cout << std::endl;
    }

    // 绘制检测结果
    drawPalmBoxes(image, boxes);

    // 可选：显示或保存图像
    // cv::imshow("Palm Detection", image);
    // cv::waitKey(0);
    // cv::imwrite("palm_detect_result.jpg", image);

    return image;
}

std::string DebugNv21Saver::getCurrentDate()
{
    auto now = std::chrono::system_clock::now();

    std::time_t now_time =
        std::chrono::system_clock::to_time_t(now);

    std::tm local_tm;

    localtime_r(&now_time, &local_tm);

    char buffer[16] = {0};

    std::strftime(
        buffer,
        sizeof(buffer),
        "%Y%m%d",
        &local_tm);

    return std::string(buffer);
}
// 递归创建目录

bool DebugNv21Saver::createDirectoryRecursive(
    const std::string &path)
{
    if (path.empty())
    {
        return false;
    }

    // 已存在
    struct stat st;

    if (stat(path.c_str(), &st) == 0)
    {
        return S_ISDIR(st.st_mode);
    }

    std::string current_path;

    for (size_t i = 0; i < path.size(); ++i)
    {
        current_path += path[i];

        // 遇到 '/'
        if (path[i] == '/')
        {
            if (current_path.empty())
            {
                continue;
            }

            if (stat(current_path.c_str(), &st) != 0)
            {
                if (mkdir(current_path.c_str(), 0755) != 0)
                {
                    if (errno != EEXIST)
                    {
                        std::cerr
                            << "[Debug] mkdir failed: "
                            << current_path
                            << " errno="
                            << errno
                            << std::endl;

                        return false;
                    }
                }
            }
        }
    }

    // 创建最后一级目录
    if (stat(current_path.c_str(), &st) != 0)
    {
        if (mkdir(current_path.c_str(), 0755) != 0)
        {
            if (errno != EEXIST)
            {
                std::cerr
                    << "[Debug] mkdir failed: "
                    << current_path
                    << " errno="
                    << errno
                    << std::endl;

                return false;
            }
        }
    }

    return true;
}

// =====================================================
// 递归删除目录
//
// 删除逻辑：
//   文件      -> unlink()
//   子目录    -> 递归删除
//   空目录    -> rmdir()
//
// 不经过 system() / shell
// =====================================================

bool DebugNv21Saver::removeDirectoryRecursive(
    const std::string &path)
{
    if (path.empty())
    {
        return false;
    }

    struct stat st;

    // =================================================
    // 检查路径
    // =================================================

    if (lstat(
            path.c_str(),
            &st) != 0)
    {
        // 不存在，认为已经删除
        if (errno == ENOENT)
        {
            return true;
        }

        std::cerr
            << "[Debug] lstat failed: "
            << path
            << " errno="
            << errno
            << std::endl;

        return false;
    }

    // =================================================
    // 如果不是目录，直接删除
    // =================================================

    if (!S_ISDIR(st.st_mode))
    {
        if (unlink(path.c_str()) != 0)
        {
            std::cerr
                << "[Debug] unlink failed: "
                << path
                << " errno="
                << errno
                << std::endl;

            return false;
        }

        return true;
    }

    // =================================================
    // 打开目录
    // =================================================

    DIR *dir =
        opendir(path.c_str());

    if (dir == nullptr)
    {
        std::cerr
            << "[Debug] opendir failed: "
            << path
            << " errno="
            << errno
            << std::endl;

        return false;
    }

    bool success = true;

    struct dirent *entry;

    // =================================================
    // 遍历目录
    // =================================================

    while ((entry = readdir(dir)) != nullptr)
    {
        std::string name =
            entry->d_name;

        // 跳过 . 和 ..
        if (name == "." ||
            name == "..")
        {
            continue;
        }

        std::string child_path =
            path +
            "/" +
            name;

        // =================================================
        // 递归删除
        // =================================================

        if (!removeDirectoryRecursive(
                child_path))
        {
            success = false;
        }
    }

    // =================================================
    // 关闭目录
    // =================================================

    closedir(dir);

    // =================================================
    // 如果子文件删除失败
    // 不删除父目录
    // =================================================

    if (!success)
    {
        return false;
    }

    // =================================================
    // 删除空目录
    // =================================================

    if (rmdir(path.c_str()) != 0)
    {
        // 可能已经被其他线程/进程删除
        if (errno == ENOENT)
        {
            return true;
        }

        std::cerr
            << "[Debug] rmdir failed: "
            << path
            << " errno="
            << errno
            << std::endl;

        return false;
    }

    return true;
}

// 删除过期目录
// =====================================================
// 删除过期目录
//
// 目录结构：
//
// root_path/
// ├── task_name/
// │   ├── device_sn/
// │   │   ├── YYYYMMDD/
// │   │   │   ├── EXISTS/
// │   │   │   ├── MIDDLE/
// │   │   │   └── NONE/
// │   │   └── YYYYMMDD/
// │   └── device_sn/
// └── task_name/
//
// 清理规则：
//
// 1. 同一个 device_sn 下日期目录 < 5 个：
//    不执行 keep_days_ 过期删除。
//
// 2. 日期目录 >= 5 个：
//    删除超过 keep_days_ 的日期目录。
//
// 3. root_path 总文件大小 > 10GB：
//    跨 task/device 查找最老日期目录，删除后重新统计。
//    直到 root_path <= 10GB。
//
// 注意：
// 10GB 存储压力清理优先级高于“至少保留5个日期目录”。
// =====================================================

void DebugNv21Saver::removeExpiredDirectories(
    const std::string &root_path)
{
    if (root_path.empty())
    {
        std::cerr
            << "[Debug] root path is empty"
            << std::endl;

        return;
    }

    // =================================================
    // 配置
    // =================================================

    constexpr uint64_t MAX_STORAGE_BYTES =
        10ULL *
        1024ULL *
        1024ULL *
        1024ULL;

    constexpr size_t MIN_DATE_DIRECTORY_COUNT = 5;

    // =================================================
    // 计算过期日期
    // =================================================

    auto now =
        std::chrono::system_clock::now();

    auto expire_time =
        now -
        std::chrono::hours(
            24 * keep_days_);

    std::time_t expire_tt =
        std::chrono::system_clock::to_time_t(
            expire_time);

    std::tm expire_tm;

    localtime_r(
        &expire_tt,
        &expire_tm);

    char expire_date[16] = {0};

    std::strftime(
        expire_date,
        sizeof(expire_date),
        "%Y%m%d",
        &expire_tm);

    // =================================================
    // 第一阶段
    //
    // 按 keep_days_ 删除过期日期目录
    // =================================================

    DIR *root_dir =
        opendir(root_path.c_str());

    if (root_dir == nullptr)
    {
        if (errno == ENOENT)
        {
            return;
        }

        std::cerr
            << "[Debug] open root dir failed: "
            << root_path
            << " errno="
            << errno
            << std::endl;

        return;
    }

    struct dirent *task_entry;

    // =================================================
    // 第一层：task_name
    // =================================================

    while ((task_entry = readdir(root_dir)) != nullptr)
    {
        std::string task_name =
            task_entry->d_name;

        if (task_name == "." ||
            task_name == "..")
        {
            continue;
        }

        std::string task_path =
            root_path +
            "/" +
            task_name;

        struct stat task_st;

        if (stat(
                task_path.c_str(),
                &task_st) != 0)
        {
            continue;
        }

        if (!S_ISDIR(task_st.st_mode))
        {
            continue;
        }

        // =================================================
        // 第二层：device_sn
        // =================================================

        DIR *device_dir =
            opendir(task_path.c_str());

        if (device_dir == nullptr)
        {
            std::cerr
                << "[Debug] open task dir failed: "
                << task_path
                << std::endl;

            continue;
        }

        struct dirent *device_entry;

        while ((device_entry = readdir(device_dir)) != nullptr)
        {
            std::string device_sn =
                device_entry->d_name;

            if (device_sn == "." ||
                device_sn == "..")
            {
                continue;
            }

            std::string device_path =
                task_path +
                "/" +
                device_sn;

            struct stat device_st;

            if (stat(
                    device_path.c_str(),
                    &device_st) != 0)
            {
                continue;
            }

            if (!S_ISDIR(device_st.st_mode))
            {
                continue;
            }

            // =================================================
            // 获取日期目录
            // =================================================

            std::vector<std::string> date_directories;

            DIR *date_dir =
                opendir(device_path.c_str());

            if (date_dir == nullptr)
            {
                continue;
            }

            struct dirent *date_entry;

            while ((date_entry = readdir(date_dir)) != nullptr)
            {
                std::string date_name =
                    date_entry->d_name;

                if (date_name == "." ||
                    date_name == "..")
                {
                    continue;
                }

                // 必须是 YYYYMMDD
                if (date_name.size() != 8)
                {
                    continue;
                }

                bool valid_date = true;

                for (char c : date_name)
                {
                    if (!std::isdigit(
                            static_cast<unsigned char>(c)))
                    {
                        valid_date = false;
                        break;
                    }
                }

                if (!valid_date)
                {
                    continue;
                }

                std::string date_path =
                    device_path +
                    "/" +
                    date_name;

                struct stat date_st;

                if (stat(
                        date_path.c_str(),
                        &date_st) != 0)
                {
                    continue;
                }

                if (!S_ISDIR(date_st.st_mode))
                {
                    continue;
                }

                date_directories.push_back(
                    date_name);
            }

            closedir(date_dir);

            // =================================================
            // 日期目录少于5个
            //
            // 不进行 keep_days_ 清理
            // =================================================

            if (date_directories.size() <
                MIN_DATE_DIRECTORY_COUNT)
            {
                std::cout
                    << "[Debug] skip expired cleanup: "
                    << device_path
                    << ", date count="
                    << date_directories.size()
                    << " < "
                    << MIN_DATE_DIRECTORY_COUNT
                    << std::endl;

                continue;
            }

            // =================================================
            // 删除过期目录
            // =================================================

            for (const auto &date_name :
                 date_directories)
            {
                if (date_name >= expire_date)
                {
                    continue;
                }

                std::string date_path =
                    device_path +
                    "/" +
                    date_name;

                std::cout
                    << "[Debug] remove expired dir: "
                    << date_path
                    << std::endl;

                if (!removeDirectoryRecursive(
                        date_path))
                {
                    std::cerr
                        << "[Debug] remove expired dir failed: "
                        << date_path
                        << std::endl;
                }
            }
        }

        closedir(device_dir);
    }

    closedir(root_dir);

    // =================================================
    // 第二阶段
    //
    // 检查 root_path 总存储大小
    // =================================================

    auto calculateDirectorySize =
        [&](const std::string &path,
            auto &&self) -> uint64_t
    {
        uint64_t total_size = 0;

        DIR *dir =
            opendir(path.c_str());

        if (dir == nullptr)
        {
            return 0;
        }

        struct dirent *entry;

        while ((entry = readdir(dir)) != nullptr)
        {
            std::string name =
                entry->d_name;

            if (name == "." ||
                name == "..")
            {
                continue;
            }

            std::string full_path =
                path +
                "/" +
                name;

            struct stat st;

            if (stat(
                    full_path.c_str(),
                    &st) != 0)
            {
                continue;
            }

            if (S_ISDIR(st.st_mode))
            {
                total_size +=
                    self(
                        full_path,
                        self);
            }
            else if (S_ISREG(st.st_mode))
            {
                total_size +=
                    static_cast<uint64_t>(
                        st.st_size);
            }
        }

        closedir(dir);

        return total_size;
    };

    // =================================================
    // 获取当前 root_path 大小
    // =================================================

    uint64_t total_size =
        calculateDirectorySize(
            root_path,
            calculateDirectorySize);

    std::cout
        << "[Debug] root storage usage: "
        << static_cast<double>(total_size) /
               (1024.0 * 1024.0 * 1024.0)
        << " GB"
        << std::endl;

    // =================================================
    // 超过10GB
    // 不断删除最老日期目录
    // =================================================

    while (total_size >
           MAX_STORAGE_BYTES)
    {
        std::string oldest_date;

        std::string oldest_date_path;

        // =================================================
        // 搜索整个 root_path
        // 找最老 YYYYMMDD
        // =================================================

        DIR *task_dir =
            opendir(root_path.c_str());

        if (task_dir == nullptr)
        {
            break;
        }

        struct dirent *task_entry;

        while ((task_entry = readdir(task_dir)) != nullptr)
        {
            std::string task_name =
                task_entry->d_name;

            if (task_name == "." ||
                task_name == "..")
            {
                continue;
            }

            std::string task_path =
                root_path +
                "/" +
                task_name;

            struct stat task_st;

            if (stat(
                    task_path.c_str(),
                    &task_st) != 0 ||
                !S_ISDIR(task_st.st_mode))
            {
                continue;
            }

            // =================================================
            // device_sn
            // =================================================

            DIR *device_dir =
                opendir(task_path.c_str());

            if (device_dir == nullptr)
            {
                continue;
            }

            struct dirent *device_entry;

            while ((device_entry = readdir(device_dir)) != nullptr)
            {
                std::string device_sn =
                    device_entry->d_name;

                if (device_sn == "." ||
                    device_sn == "..")
                {
                    continue;
                }

                std::string device_path =
                    task_path +
                    "/" +
                    device_sn;

                struct stat device_st;

                if (stat(
                        device_path.c_str(),
                        &device_st) != 0 ||
                    !S_ISDIR(device_st.st_mode))
                {
                    continue;
                }

                // =================================================
                // 日期目录
                // =================================================

                DIR *date_dir =
                    opendir(device_path.c_str());

                if (date_dir == nullptr)
                {
                    continue;
                }

                struct dirent *date_entry;

                while ((date_entry = readdir(date_dir)) != nullptr)
                {
                    std::string date_name =
                        date_entry->d_name;

                    if (date_name == "." ||
                        date_name == "..")
                    {
                        continue;
                    }

                    if (date_name.size() != 8)
                    {
                        continue;
                    }

                    bool valid_date = true;

                    for (char c : date_name)
                    {
                        if (!std::isdigit(
                                static_cast<unsigned char>(c)))
                        {
                            valid_date = false;
                            break;
                        }
                    }

                    if (!valid_date)
                    {
                        continue;
                    }

                    std::string date_path =
                        device_path +
                        "/" +
                        date_name;

                    struct stat date_st;

                    if (stat(
                            date_path.c_str(),
                            &date_st) != 0 ||
                        !S_ISDIR(date_st.st_mode))
                    {
                        continue;
                    }

                    // =================================================
                    // 找最老日期
                    // =================================================

                    if (oldest_date.empty() ||
                        date_name < oldest_date)
                    {
                        oldest_date =
                            date_name;

                        oldest_date_path =
                            date_path;
                    }
                }

                closedir(date_dir);
            }

            closedir(device_dir);
        }

        closedir(task_dir);

        // =================================================
        // 没找到日期目录
        // 防止死循环
        // =================================================

        if (oldest_date_path.empty())
        {
            std::cerr
                << "[Debug] storage exceeds 10GB, "
                   "but no date directory found"
                << std::endl;

            break;
        }

        // =================================================
        // 删除最老日期目录
        // =================================================

        std::cout
            << "[Debug] storage exceeds 10GB, "
               "remove oldest date dir: "
            << oldest_date_path
            << std::endl;

        if (!removeDirectoryRecursive(
                oldest_date_path))
        {
            std::cerr
                << "[Debug] remove oldest date dir failed: "
                << oldest_date_path
                << std::endl;

            break;
        }

        // =================================================
        // 重新计算 root_path 大小
        // =================================================

        total_size =
            calculateDirectorySize(
                root_path,
                calculateDirectorySize);

        std::cout
            << "[Debug] storage usage after cleanup: "
            << static_cast<double>(total_size) /
                   (1024.0 * 1024.0 * 1024.0)
            << " GB"
            << std::endl;
    }
}

bool DebugNv21Saver::checkRootDiskSpace()
{
    struct statvfs stat;

    if (statvfs("/", &stat) != 0)
    {
        std::cerr
            << "[Debug] statvfs failed, errno="
            << errno
            << std::endl;

        return true;
    }

    uint64_t available_bytes =
        static_cast<uint64_t>(stat.f_bavail) *
        static_cast<uint64_t>(stat.f_frsize);

    constexpr uint64_t MIN_FREE_SPACE_BYTES =
        5ULL *
        1024ULL *
        1024ULL *
        1024ULL;

    double available_gb =
        static_cast<double>(available_bytes) /
        (1024.0 * 1024.0 * 1024.0);

    std::cout
        << "[Debug] root filesystem available space: "
        << std::fixed
        << std::setprecision(2)
        << available_gb
        << " GB"
        << std::endl;

    if (available_bytes < MIN_FREE_SPACE_BYTES)
    {
        is_save_debug_image_ = false;

        std::cout
            << "[Debug] root filesystem free space < 5GB, "
            << "disable debug image saving"
            << std::endl;

        return false;
    }

    return true;
}


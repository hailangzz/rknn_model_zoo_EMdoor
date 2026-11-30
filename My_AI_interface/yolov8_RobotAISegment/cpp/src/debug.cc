#include "debug.h"

#include <sys/stat.h>
#include <sys/types.h>
#include <errno.h>

#include <algorithm>
#include <iomanip>
#include <iostream>

// 存图压缩尺寸（原图常见 1920x1080，约减半像素量）
static constexpr int kSaveImageWidth = 1024;
static constexpr int kSaveImageHeight = 574;

// 存盘前缩放到固定尺寸；已是目标尺寸则直接返回原图引用语义的拷贝避免多余 resize
static cv::Mat prepareImageForSave(const cv::Mat &image)
{
    if (image.empty())
    {
        return image;
    }
    if (image.cols == kSaveImageWidth && image.rows == kSaveImageHeight)
    {
        return image;
    }
    cv::Mat resized;
    cv::resize(
        image,
        resized,
        cv::Size(kSaveImageWidth, kSaveImageHeight),
        0,
        0,
        cv::INTER_AREA);
    return resized;
}

// =====================================================
// 递归创建目录（mkdir -p）
// =====================================================

static bool createDirectories(
    const std::string &path)
{
    if (path.empty())
    {
        return false;
    }

    std::string current;

    for (size_t i = 0; i < path.size(); ++i)
    {
        current += path[i];

        // 遇到 '/' 或最后一个字符
        if (path[i] == '/' ||
            i == path.size() - 1)
        {
            // 跳过空路径
            if (current.empty())
            {
                continue;
            }

            struct stat st;

            // 不存在则创建
            if (stat(current.c_str(), &st) != 0)
            {
                if (mkdir(current.c_str(), 0777) != 0)
                {
                    // 已存在不算失败
                    if (errno != EEXIST)
                    {
                        std::cerr
                            << "[Debug] mkdir failed: "
                            << current
                            << " errno="
                            << errno
                            << std::endl;

                        return false;
                    }
                }
            }
        }
    }

    return true;
}

std::string Debug::getDeviceSN(const std::string &file_path)
{
    std::ifstream ifs(file_path);

    if (!ifs.is_open())
    {
        return "";
    }

    std::string line;

    while (std::getline(ifs, line))
    {
        auto pos = line.find("\"sn\"");

        if (pos != std::string::npos)
        {
            // 从 "sn" 的位置开始寻找冒号
            auto colon = line.find(":", pos);

            if (colon == std::string::npos)
            {
                continue;
            }

            auto first_quote = line.find("\"", colon + 1);

            auto second_quote = line.find("\"", first_quote + 1);

            if (first_quote != std::string::npos &&
                second_quote != std::string::npos)
            {
                return line.substr(
                    first_quote + 1,
                    second_quote - first_quote - 1);
            }
        }
    }

    return "";
}

// =====================================================
// Constructor
// =====================================================

Debug::Debug(
    const std::string &debug_image_save_path,
    bool is_save_debug_image,
    int fps_limit)
    : debug_image_save_path_(debug_image_save_path),
      is_save_debug_image_(is_save_debug_image),
      fps_limit_(fps_limit)
{
    // 自动创建目录
    if (!createDirectories(debug_image_save_path_))
    {
        std::cerr
            << "[Debug] create dir failed: "
            << debug_image_save_path_
            << std::endl;
    }
    else
    {
        std::cout
            << "[Debug] save path: "
            << debug_image_save_path_
            << std::endl;
    }

    // FPS限频
    if (fps_limit_ > 0)
    {
        save_interval_ms_ =
            1000 / fps_limit_;
    }
    else
    {
        save_interval_ms_ = 0;
    }

    // 获取设备SN码
    device_id_sn =
        getDeviceSN(produce_info_path_);
}

// =====================================================
// 生成文件名
// =====================================================

std::string Debug::generateFileName(
    const std::string &tag)
{
    auto now =
        std::chrono::system_clock::now();

    auto time_t_now =
        std::chrono::system_clock::to_time_t(now);

    auto ms =
        std::chrono::duration_cast<
            std::chrono::milliseconds>(
            now.time_since_epoch()) %
        1000;

    std::tm tm_time;

    localtime_r(
        &time_t_now,
        &tm_time);

    std::ostringstream oss;

    oss << debug_image_save_path_ << "/";

    oss << std::put_time(
        &tm_time,
        "%Y%m%d_%H%M%S");

    oss << "_"
        << std::setw(3)
        << std::setfill('0')
        << ms.count();

    if (!tag.empty())
    {
        oss << "_"
            << tag;
    }

    oss << ".jpg";

    return oss.str();
}

// =====================================================
// 保存图片
// =====================================================

void Debug::saveIfDetected(
    const cv::Mat &image,
    const std::string &tag)
{
    // 开关关闭
    if (!is_save_debug_image_)
    {
        return;
    }

    // 空图
    if (image.empty())
    {
        std::cerr
            << "[Debug] image empty"
            << std::endl;

        return;
    }

    // =================================================
    // 限频
    // =================================================

    int64_t now_ms =
        std::chrono::duration_cast<
            std::chrono::milliseconds>(
            std::chrono::steady_clock::now()
                .time_since_epoch())
            .count();

    int64_t last_ms =
        last_save_time_ms_.load();

    if (save_interval_ms_ > 0 &&
        now_ms - last_ms < save_interval_ms_)
    {
        return;
    }

    // 更新时间
    last_save_time_ms_.store(now_ms);

    // =================================================
    // 线程锁
    // =================================================

    std::lock_guard<std::mutex> lock(mutex_);

    // =================================================
    // 存盘前压缩到 1024x574
    // =================================================

    cv::Mat save_image = prepareImageForSave(image);

    if (!save_image.isContinuous())
    {
        save_image = save_image.clone();
    }

    // =================================================
    // 文件名
    // =================================================

    std::string filename =
        generateFileName(tag);

    // =================================================
    // RK image buffer
    // =================================================

    image_buffer_t buf;

    memset(
        &buf,
        0,
        sizeof(buf));

    buf.width = save_image.cols;

    buf.height = save_image.rows;

    buf.format = IMAGE_FORMAT_RGB888;

    buf.size =
        save_image.total() *
        save_image.elemSize();

    buf.virt_addr =
        (unsigned char *)save_image.data;

    // =================================================
    // 保存
    // =================================================

    int ret =
        write_image(
            filename.c_str(),
            &buf);

    if (ret != 0)
    {
        std::cerr
            << "[Debug] save failed: "
            << filename
            << std::endl;
    }
    else
    {
        std::cout
            << "[Debug] saved: "
            << filename
            << std::endl;
    }
}

void Debug::setDebugImageSavePath(const std::string &path)
{
    std::lock_guard<std::mutex> lock(mutex_);

    debug_image_save_path_ = path;

    if (!createDirectories(debug_image_save_path_))
    {
        std::cerr
            << "[Debug] create dir failed: "
            << debug_image_save_path_
            << std::endl;
    }
}

void Debug::updateSavedPoseImageCount(TargetStatus status)
{
    std::lock_guard<std::mutex> lock(mutex_);

    switch (status)
    {
    case TargetStatus::EXISTS:
        saved_pose_exist_target_image_count_++;
        break;

    case TargetStatus::MIDDLE:
        // 可选：单独统计 middle
        saved_pose_middle_target_image_count_++;
        break;

    case TargetStatus::NONE:
        saved_pose_null_target_image_count_++;
        break;

    default:
        break;
    }
}

int Debug::getSavedPoseImageCount(TargetStatus status)
{
    std::lock_guard<std::mutex> lock(mutex_);

    switch (status)
    {
    case TargetStatus::EXISTS:
        return saved_pose_exist_target_image_count_;

    case TargetStatus::MIDDLE:
        return saved_pose_middle_target_image_count_;

    case TargetStatus::NONE:
        return saved_pose_null_target_image_count_;

    default:
        return 0;
    }
}

std::string Debug::buildSaveDirectory(
    const std::string &task_name,
    TargetStatus status)
{
    std::string today = getCurrentDate();

    std::string sn =
        device_id_sn.empty()
            ? "unknown_sn"
            : device_id_sn;

    std::string save_dir =
        debug_image_save_path_ + "/" +
        task_name + "/" +
        sn + "/" +
        today + "/" +
        TargetStatusToStr(status);

    return save_dir;
}

void Debug::saveSegLabel(
    const cv::Mat &image,
    const std::vector<std::vector<cv::Point>> &contours,
    const std::vector<int> &cls_ids,
    const std::string &task_name,
    const std::string &save_sample_info_string,
    TargetStatus status)
{
    // =================================================
    // 开关检查
    // =================================================

    if (!is_save_debug_image_)
    {
        return;
    }

    // =================================================
    // 图像检查
    // =================================================

    if (image.empty())
    {
        std::cerr
            << "[Debug] saveSegLabel image empty"
            << std::endl;

        return;
    }

    // =================================================
    // contour 与 cls_id 数量检查
    // =================================================

    if (!contours.empty() &&
        contours.size() != cls_ids.size())
    {
        std::cerr
            << "[Debug] contours.size != cls_ids.size"
            << std::endl;

        return;
    }

    // =================================================
    // 锁
    // =================================================

    std::lock_guard<std::mutex> lock(mutex_);
    // =================================================
    // 获取目录
    // =================================================

    std::string save_dir =
        buildSaveDirectory(
            task_name,
            status);

    // =================================================
    // 创建目录
    // =================================================

    if (!createDirectoryRecursive(save_dir))
    {
        std::cerr
            << "[Debug] create save dir failed: "
            << save_dir
            << std::endl;

        return;
    }

    // =================================================
    // 时间戳
    // =================================================

    int64_t timestamp_ms =
        getCurrentTimestampMs();

    // =================================================
    // 文件名
    // =================================================

    std::string image_filename =
        save_dir + "/" +
        std::to_string(timestamp_ms) + "_" + save_sample_info_string +
        ".jpg";

    std::string label_filename =
        save_dir + "/" +
        std::to_string(timestamp_ms) + "_" + save_sample_info_string +
        ".txt";

    // =================================================
    // 保存图片（压缩到 1024x574）
    // 标签仍按原图像素归一化，相对坐标与缩放后图一致
    // =================================================

    cv::Mat save_image = prepareImageForSave(image);

    if (!save_image.isContinuous())
    {
        save_image = save_image.clone();
    }

    image_buffer_t buf;

    memset(
        &buf,
        0,
        sizeof(buf));

    buf.width =
        save_image.cols;

    buf.height =
        save_image.rows;

    buf.format =
        IMAGE_FORMAT_RGB888;

    buf.size =
        save_image.total() *
        save_image.elemSize();

    buf.virt_addr =
        (unsigned char *)save_image.data;

    int ret =
        write_image(
            image_filename.c_str(),
            &buf);

    if (ret != 0)
    {
        std::cerr
            << "[Debug] image save failed: "
            << image_filename
            << std::endl;

        return;
    }

    std::cout
        << "[Debug] image saved: "
        << image_filename
        << " ("
        << save_image.cols
        << "x"
        << save_image.rows
        << ")"
        << std::endl;

    // =================================================
    // contour 为空
    // 只保存图片，不保存 txt
    // =================================================

    if (contours.empty())
    {
        std::cout
            << "[Debug] contours empty, skip label save"
            << std::endl;

        return;
    }

    // =================================================
    // 打开 label 文件
    // =================================================

    std::ofstream ofs(label_filename);

    if (!ofs.is_open())
    {
        std::cerr
            << "[Debug] open label file failed: "
            << label_filename
            << std::endl;

        return;
    }

    // =================================================
    // 图像尺寸（用原图归一化，缩放后相对位置不变）
    // =================================================

    const float img_w =
        static_cast<float>(image.cols);

    const float img_h =
        static_cast<float>(image.rows);

    // =================================================
    // 写入 contour
    // =================================================

    for (size_t i = 0;
         i < contours.size();
         i++)
    {
        const auto &contour =
            contours[i];

        const int cls_id =
            cls_ids[i];

        // 至少需要3个点
        if (contour.size() < 3)
        {
            continue;
        }

        // class id
        ofs << cls_id;

        // polygon 点
        for (const auto &pt : contour)
        {
            float x =
                static_cast<float>(pt.x) / img_w;

            float y =
                static_cast<float>(pt.y) / img_h;

            // clamp 到 [0,1]
            x = std::max(
                0.0f,
                std::min(1.0f, x));

            y = std::max(
                0.0f,
                std::min(1.0f, y));

            ofs << " "
                << std::fixed
                << std::setprecision(6)
                << x
                << " "
                << y;
        }

        ofs << "\n";
    }

    ofs.close();

    // =================================================
    // 输出日志
    // =================================================

    std::cout
        << "[Debug] seg label saved: "
        << label_filename
        << std::endl;
}

// 获取当前日期，格式为YYYYMMDD
std::string Debug::getCurrentDate()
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
bool Debug::createDirectoryRecursive(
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

bool Debug::removeDirectoryRecursive(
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

void Debug::removeExpiredDirectories(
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

int64_t Debug::getCurrentTimestampMs()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

std::string Debug::set_ai_capture_save_info(
    const std::string &device_id_sn,
    const std::string &model_task_type,
    const std::string &target_status,
    float confidence)
{
    float safe_confidence = std::max(0.0f, confidence);
    ai_capture_save_info_.device_id_sn = device_id_sn;
    ai_capture_save_info_.model_task_type = model_task_type;
    ai_capture_save_info_.has_target = target_status;
    ai_capture_save_info_.confidence = confidence;

    std::ostringstream oss;
    // confidence 保留三位小数
    oss << device_id_sn
        << "_" << model_task_type
        << "_" << target_status
        << "_" << std::fixed
        << std::setprecision(3)
        << safe_confidence;

    return oss.str();
}

std::string Debug::set_ai_capture_save_info_multiclass(
    const std::string &device_id_sn,
    const std::string &model_task_type,
    const std::string &target_status,
    const std::vector<std::string> &class_names,
    const std::vector<float> &class_max_scores)
{
    float global_max = 0.0f;
    for (float s : class_max_scores)
        global_max = std::max(global_max, s);

    ai_capture_save_info_.device_id_sn = device_id_sn;
    ai_capture_save_info_.model_task_type = model_task_type;
    ai_capture_save_info_.has_target = target_status;
    ai_capture_save_info_.confidence = global_max;

    // sn_task_status_carpet-0.925_wire-0.000_liquid-0.310_plasticbag-0.000
    std::ostringstream oss;
    oss << device_id_sn
        << "_" << model_task_type
        << "_" << target_status;

    const size_t n = std::min(class_names.size(), class_max_scores.size());
    for (size_t i = 0; i < n; ++i)
    {
        float s = std::max(0.0f, class_max_scores[i]);
        oss << "_" << class_names[i]
            << "-" << std::fixed << std::setprecision(3) << s;
    }

    return oss.str();
}

bool Debug::checkRootDiskSpace()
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
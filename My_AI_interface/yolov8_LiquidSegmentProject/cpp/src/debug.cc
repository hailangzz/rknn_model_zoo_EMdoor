#include "debug.h"

#include <sys/stat.h>
#include <sys/types.h>
#include <errno.h>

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
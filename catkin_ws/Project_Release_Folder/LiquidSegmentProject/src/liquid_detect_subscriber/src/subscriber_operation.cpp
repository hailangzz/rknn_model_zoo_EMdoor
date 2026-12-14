#include "subscriber_operation.h"

#include <fstream>
#include <iomanip>
#include <atomic>
#include <mutex>

// 将xyz数据点，写入到本地文件中
void appendCoordsToFile(
    liquid_detect_msgs::ObjectCameraDetectResult& dst,
    const std::string& file_path)
{
    static std::mutex file_mutex;
    std::lock_guard<std::mutex> lock(file_mutex);

    static std::ofstream ofs(file_path, std::ios::out | std::ios::app);
    if (!ofs.is_open()) {
        ROS_ERROR("Failed to open file: %s", file_path.c_str());
        return;
    }

    ofs << std::fixed << std::setprecision(6);

    for (size_t i = 0; i < dst.coords.size(); ++i) {
        ofs << dst.coords[i].x << ","
            << dst.coords[i].y << ","
            << dst.coords[i].z;

        if (i != dst.coords.size() - 1) {
            ofs << " ";
        }
    }

    ofs << "\n";
}


BaseDetectNode::BaseDetectNode(ros::NodeHandle& nh)
    {
      nh_ = nh;
      has_new_frame_ = false;
      has_pose_ = false;
      running_ = true;
      infer_enable_ = false;  // 默认允许推理
    nh_.param<bool>("publish_debug_image", publish_debug_image_, true);

      /* 初始化模型 */
      if (!base_model_init("./config/cfg.txt"))
      {
          ROS_FATAL("Failed to init base model");
          throw std::runtime_error("model init failed");
      }

      /* 订阅图像 */
      image_sub_ = nh_.subscribe( image_sub_topic_, 1, &BaseDetectNode::imageCallback, this);
      pose_sub_ = nh_.subscribe(pose_sub_topic_, 1, &BaseDetectNode::poseCallback, this);

      //  新增：发布检测结果
      detect_result_pub_ = nh_.advertise<liquid_detect_msgs::ObjectCameraDetectResultArray>( detect_result_pub_topic_, 1);

      // 新增：发布带检测框图像
      if (publish_debug_image_)
        debug_image_pub_ = nh_.advertise<sensor_msgs::Image>(debug_image_pub_topic_, 1);

      /* 启动 ROS 参数监控线程 */
      rosparam_monitor_thread_ = std::thread(&BaseDetectNode::rosparamMonitorLoop, this);

      ROS_INFO("BaseDetectNode initialized");
    }

BaseDetectNode::~BaseDetectNode()
    {
        shutdown();
    }

void BaseDetectNode::create_infer_thread(){
    try
    {
        if (!infer_thread_.joinable())   // ⭐ 防重复
        {
            infer_thread_ = std::thread(&BaseDetectNode::inferenceLoop, this);
        }
    }
    catch (const std::exception& e)
    {
        ROS_ERROR("infer_thread_ exception: %s", e.what());
    }
}

void BaseDetectNode::imageCallback(const sensor_msgs::ImageConstPtr& msg)
    {
        try
        {
            cv::Mat img = cv_bridge::toCvShare(msg, "rgb8")->image;

            {
                std::lock_guard<std::mutex> lock(frame_mutex_);
                latest_frame_ = img.clone();
                has_new_frame_ = true;
            }

            frame_cv_.notify_one();
        }
        catch (const cv_bridge::Exception& e)
        {
            ROS_ERROR("cv_bridge exception: %s", e.what());
        }
    }

void BaseDetectNode::poseCallback(const geometry_msgs::PoseWithCovarianceStampedConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(pose_mutex_);
    latest_pose_ = *msg;
    has_pose_ = true;
}

    /* ============ 推理主循环 ============ */
void BaseDetectNode::inferenceLoop()
{
    // ROS_INFO("YOLOv8 inference thread started");

    while (ros::ok() && running_)
    {

        cv::Mat img;

        /* ---------- 等待新帧 ---------- */
        {
            std::unique_lock<std::mutex> lock(frame_mutex_);
            frame_cv_.wait(lock, [this] {
                return (has_new_frame_ && infer_enable_) || !running_ || !ros::ok();
            });

            if (!running_ || !ros::ok())
                break;

            img = latest_frame_.clone();
            has_new_frame_ = false;
        }

        /* ---------- 获取 pose（只用于存图采样，没有 pose 时检测照常运行） ---------- */
        geometry_msgs::PoseWithCovarianceStamped current_pose;
        bool has_pose = false;
        {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            if (has_pose_)
            {
                current_pose = latest_pose_;
                has_pose = true;
            }
        }

        if (!has_pose)
        {
            ROS_WARN_THROTTLE(30.0, "No pose received yet: detection runs normally, "
                                    "but pose-based image saving is disabled.");
        }

        const Eigen::Vector3d position(
            current_pose.pose.pose.position.x,
            current_pose.pose.pose.position.y,
            current_pose.pose.pose.position.z);

        const Eigen::Quaterniond q(
            current_pose.pose.pose.orientation.w,
            current_pose.pose.pose.orientation.x,
            current_pose.pose.pose.orientation.y,
            current_pose.pose.pose.orientation.z);

        /* ---------- 推理 ---------- */
        const bool infer_ret = has_pose
            ? base_detect_infer(img, camera_coordinates_results_, position, q)
            : base_detect_infer(img, camera_coordinates_results_);

        if (!infer_ret)
            {
                ROS_DEBUG("No valid object detected, skip publish");
                continue;
            }

        ROS_DEBUG("base_detect_infer finished");

        /* ---------- 构造 ROS 消息 ---------- */
        liquid_detect_msgs::ObjectCameraDetectResultArray msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = camera_coordinate_system_flag_;   // 很重要

        for (const auto& r : camera_coordinates_results_)
            {

                liquid_detect_msgs::ObjectCameraDetectResult one;
                convertToMsg(r, one);
                if(one.coords.size() < 11)  // 过滤边缘点过少的目标（根据经验，边缘点过少的目标，往往是误检或者异常值），如果一个目标的边缘点小于11个，则丢弃该目标。
                {
                    continue;
                }
                msg.results.push_back(one);
            }

        /* ---------- 发布 ---------- */

        if (msg.results.empty())  // 过滤掉没有有效检测结果的消息，避免发布空消息（根据经验，没有检测结果时，往往是误检或者异常值），如果本次推理没有任何有效目标，则不发布消息。
        {
            continue;
        }
        detect_result_pub_.publish(msg);

        ROS_DEBUG("detect_result_pub_ published, size=%zu", msg.results.size());

        // 发布绘图结果
        if (publish_debug_image_)
            publishDebugImage(img, camera_coordinates_results_, msg.header);
    }

}

    /* ============ 资源释放 ============ */
void BaseDetectNode::shutdown()
{
    {
        // 在 frame_mutex_ 下修改标志再通知：否则推理线程刚判断完条件为假、尚未进入 wait 时
        // 会丢失这次唤醒，join() 永久阻塞
        std::lock_guard<std::mutex> lock(frame_mutex_);
        if (!running_)
            return;
        running_ = false;
    }
    frame_cv_.notify_all();

    if (infer_thread_.joinable())
        infer_thread_.join();

    if (rosparam_monitor_thread_.joinable())
        rosparam_monitor_thread_.join();

    base_model_release();

    ROS_INFO("BaseDetectNode shutdown complete");
}

void BaseDetectNode::publishDebugImage(const cv::Mat& img,const std::vector<ObjectCameraDetectResult>& results,const std_msgs::Header& header)
{
    if (img.empty())
        return;

    // 一定要 clone，不能修改原图
    cv::Mat debug_img = img.clone();

    for (const auto& r : results)
    {
        // ================================
        // 1. 使用像素坐标画框（关键修正点）
        // ================================
        const ObjectTargetBox& box = r.target_box;

        // 合法性保护（防止越界）
        int left   = std::max(0, box.left);
        int top    = std::max(0, box.top);
        int right  = std::min(box.right,  img.cols - 1);
        int bottom = std::min(box.bottom, img.rows - 1);

        cv::Point pt1(left, top);
        cv::Point pt2(right, bottom);

        cv::rectangle(
            debug_img,
            pt1,
            pt2,
            cv::Scalar(0, 255, 0),  // 绿色框
            2
        );

        // ================================
        // 【新增】1.1 绘制 mark 轮廓区域
        // ================================
        for (const auto& contour : r.object_contours_mark_point)
        {
            if (contour.empty()) continue;

            std::vector<std::vector<cv::Point>> draw_contours;
            draw_contours.push_back(contour);

            cv::drawContours(
                debug_img,
                draw_contours,
                -1,
                cv::Scalar(0, 0, 255),  // 红色轮廓
                2
            );
        }

        // ================================
        // 2. 画类别 + 置信度
        // ================================
        char text[64];
        snprintf(text, sizeof(text), "id:%d %.2f", r.cls_id, r.prop);

        int text_y = std::max(0, top - 5);
        cv::putText(
            debug_img,
            text,
            cv::Point(left, text_y),
            cv::FONT_HERSHEY_SIMPLEX,
            0.5,
            cv::Scalar(0, 255, 0),
            1
        );
    }

    // ================================
    // 3. OpenCV → ROS Image
    // ================================
    sensor_msgs::ImagePtr img_msg =
        cv_bridge::CvImage(header, "rgb8", debug_img).toImageMsg();

    debug_image_pub_.publish(img_msg);
}


void BaseDetectNode::convertToMsg(
    const ObjectCameraDetectResult& src,
    liquid_detect_msgs::ObjectCameraDetectResult& dst)
{
    dst.prop = src.prop;
    dst.cls_id = src.cls_id;

    dst.coords.clear();

    // // 1️⃣ 先写角点
    // for (const auto& c : src.coords) {
    //     liquid_detect_msgs::CameraCoordinate pt;
    //     pt.x = c.X;
    //     pt.y = c.Y;
    //     pt.z = c.Z;
    //     dst.coords.push_back(pt);
    // }

    // 2️⃣ 再写边缘点
    for (const auto& c : src.add_edge_point_single_pixel_camera_coordinates) {
        liquid_detect_msgs::CameraCoordinate pt;
        pt.x = c.X;
        pt.y = c.Y;
        pt.z = c.Z;
        dst.coords.push_back(pt);
    }

    // ✅ dst.coords 顺序为：角点[0~3] + 边缘点[0~N]，不假设固定长度
}


/* ============ ROS 参数监控线程 ============ */
void BaseDetectNode::rosparamMonitorLoop()
{
    ros::Rate rate(1.0); // 每秒读取一次 rosparam
    // 每 15s 热加载一次 cfg.txt：留足手动改 cfg 的时间，也避免频繁 IO
    constexpr int kCfgReloadIntervalTicks = 15;
    int tick = 0; // init 刚读过 cfg，约 15s 后才首次热加载
    while (ros::ok() && running_)
    {
        if (++tick > kCfgReloadIntervalTicks)
        {
            tick = 1;
            if (!base_reload_runtime_config())
            {
                ROS_WARN_THROTTLE(60.0, "base_reload_runtime_config failed");
            }
        }

        bool param_val = false;
        if (nh_.getParam(infer_enable_param_, param_val))
        {
            infer_enable_ = param_val;

            frame_cv_.notify_all();   // ⭐ 关键修复（防卡死）

            ROS_DEBUG("base_detect_enable = %d", (bool)infer_enable_);
        }
        rate.sleep();
    }
}

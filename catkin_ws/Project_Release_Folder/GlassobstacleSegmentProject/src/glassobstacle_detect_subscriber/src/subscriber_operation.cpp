#include "subscriber_operation.h"

#include <fstream>
#include <iomanip>

// 将xyz数据点，写入到本地文件中
void appendCoordsToFile(
    glassobstacle_detect_msgs::ObjectCameraDetectResult &dst,
    const std::string &file_path)
{
    std::ofstream ofs(file_path, std::ios::out | std::ios::app);
    if (!ofs.is_open())
    {
        ROS_ERROR("Failed to open file: %s", file_path.c_str());
        return;
    }

    ofs << std::fixed << std::setprecision(6);

    for (size_t i = 0; i < dst.coords.size(); ++i)
    {
        ofs << dst.coords[i].x << ","
            << dst.coords[i].y << ","
            << dst.coords[i].z;

        if (i != dst.coords.size() - 1)
        {
            ofs << " ";
        }
    }

    ofs << "\n"; // 写完一次换一行
    ofs.close();
}

BaseDetectNode::BaseDetectNode(ros::NodeHandle &nh)
{
    nh_ = nh;
    has_new_frame_ = false;
    has_pose_ = false;
    running_ = true;
    infer_enable_ = false; // 默认允许推理
    nh_.param<bool>("publish_debug_image", publish_debug_image_, true);

    /* 初始化模型 */
    if (!base_model_init("./config/cfg.txt"))
    {
        ROS_FATAL("Failed to init base model");
        throw std::runtime_error("model init failed");
    }

    /* 订阅图像 */
    image_sub_ = nh_.subscribe(image_sub_topic_, 1, &BaseDetectNode::imageCallback, this);
    pose_sub_ = nh_.subscribe(pose_sub_topic_, 1, &BaseDetectNode::poseCallback, this);

    //  新增：发布检测结果
    detect_result_pub_ = nh_.advertise<glassobstacle_detect_msgs::ObjectCameraDetectResultArray>(detect_result_pub_topic_, 1);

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

void BaseDetectNode::create_infer_thread()
{
    try
    {
        /* 启动推理线程 */
        infer_thread_ = std::thread(&BaseDetectNode::inferenceLoop, this);
    }
    catch (const cv_bridge::Exception &e)
    {
        ROS_ERROR("infer_thread_ exception: %s", e.what());
    }
}

void BaseDetectNode::imageCallback(const sensor_msgs::ImageConstPtr &msg)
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
    catch (const cv_bridge::Exception &e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
    }
}

void BaseDetectNode::poseCallback(
    const geometry_msgs::PoseWithCovarianceStampedConstPtr &msg)
{
    std::lock_guard<std::mutex> lock(pose_mutex_);

    latest_pose_ = *msg; // ✅ 正确写法（关键修复）
    has_pose_ = true;

    ROS_DEBUG("Pose: x=%.3f y=%.3f z=%.3f",
              latest_pose_.pose.pose.position.x,
              latest_pose_.pose.pose.position.y,
              latest_pose_.pose.pose.position.z);
}

/* ============ 推理主循环 ============ */
// void BaseDetectNode::inferenceLoop()
// {
//     // ROS_INFO("YOLOv8 inference thread started");

//     while (ros::ok() && running_)
//     {

//         cv::Mat img;

//         /* ---------- 等待新帧 ---------- */
//         {
//             std::unique_lock<std::mutex> lock(frame_mutex_);
//             frame_cv_.wait(lock, [this]
//                            { return (has_new_frame_ && infer_enable_) || !running_ || !ros::ok(); });

//             if (!running_ || !ros::ok())
//                 break;

//             img = latest_frame_.clone();
//             has_new_frame_ = false;
//         }

//         /* ---------- 推理 ---------- */
//         // ROS_DEBUG("base_detect_infer begin");
//         // base_detect_infer(img, camera_coordinates_results_);
//         if (!base_detect_infer(img, camera_coordinates_results_))
//         {
//             ROS_DEBUG("No valid object detected, skip publish");
//             std::this_thread::sleep_for(std::chrono::milliseconds(100));
//             continue;
//         }

//         ROS_DEBUG("base_detect_infer finished");

//         /* =====================================================
//          * 新增：打印 latest_pose_
//          * ===================================================== */
//         {
//             std::lock_guard<std::mutex> lock(pose_mutex_);

//             if (has_pose_)
//             {
//                 ROS_INFO(
//                     "Robot Pose:\n"
//                     "position: [%.3f, %.3f, %.3f]\n"
//                     "orientation: [%.3f, %.3f, %.3f, %.3f]",
//                     latest_pose_.pose.position.x,
//                     latest_pose_.pose.position.y,
//                     latest_pose_.pose.position.z,
//                     latest_pose_.pose.orientation.x,
//                     latest_pose_.pose.orientation.y,
//                     latest_pose_.pose.orientation.z,
//                     latest_pose_.pose.orientation.w);
//             }
//             else
//             {
//                 ROS_WARN_THROTTLE(5.0, "No pose received yet.");
//             }
//         }

//         /* ---------- 构造 ROS 消息 ---------- */
//         glassobstacle_detect_msgs::ObjectCameraDetectResultArray msg;
//         msg.header.stamp = ros::Time::now();
//         msg.header.frame_id = camera_coordinate_system_flag_; // 很重要

//         for (const auto &r : camera_coordinates_results_)
//         {
//             // ROS_INFO(
//             //     "Detect object: cls_id=%d, prop=%.3f, "
//             //     "LT(%.2f, %.2f, %.2f), RT(%.2f, %.2f, %.2f), "
//             //     "RB(%.2f, %.2f, %.2f), LB(%.2f, %.2f, %.2f)",
//             //     r.cls_id, r.prop,
//             //     r.coords[0].X, r.coords[0].Y, r.coords[0].Z,
//             //     r.coords[1].X, r.coords[1].Y, r.coords[1].Z,
//             //     r.coords[2].X, r.coords[2].Y, r.coords[2].Z,
//             //     r.coords[3].X, r.coords[3].Y, r.coords[3].Z
//             // );

//             // for (int i = 0; i < 20; ++i) {
//             //     auto& p = r.add_edge_point_single_pixel_camera_coordinates[i];
//             //     ROS_INFO(" dst : [%2d] X=%.3f, Y=%.3f, Z=%.3f\n", i, p.X, p.Y, p.Z);
//             // }

//             glassobstacle_detect_msgs::ObjectCameraDetectResult one;
//             convertToMsg(r, one);
//             msg.results.push_back(one);
//         }

//         /* ---------- 发布 ---------- */
//         detect_result_pub_.publish(msg);
//         ROS_DEBUG("detect_result_pub_ published, size=%zu", msg.results.size());

//         // 发布绘图结果
//         publishDebugImage(img, camera_coordinates_results_, msg.header);
//     }

//     // ROS_INFO("YOLOv8 inference thread exited");
// }

void BaseDetectNode::inferenceLoop()
{
    while (ros::ok() && running_)
    {
        cv::Mat img;

        geometry_msgs::PoseWithCovarianceStamped current_pose;

        /* =====================================================
         * 等待图像
         * ===================================================== */
        {
            std::unique_lock<std::mutex> lock(frame_mutex_);

            frame_cv_.wait(
                lock,
                [this]
                {
                    return (has_new_frame_ && infer_enable_) ||
                           !running_ ||
                           !ros::ok();
                });

            if (!running_ || !ros::ok())
            {
                break;
            }

            img = latest_frame_.clone();
            has_new_frame_ = false;
        }

        /* =====================================================
         * 获取 pose
         * ===================================================== */
        // 位姿仅用于存图的空间位置采样；没有位姿时仍然正常检测，只是不做基于位置的存图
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

        /* =====================================================
         * 打印 pose
         * ===================================================== */
        ROS_DEBUG(
            "Robot Pose:\n"
            "position: [%.3f, %.3f, %.3f]\n"
            "orientation: [%.3f, %.3f, %.3f, %.3f]",
            current_pose.pose.pose.position.x,
            current_pose.pose.pose.position.y,
            current_pose.pose.pose.position.z,
            current_pose.pose.pose.orientation.x,
            current_pose.pose.pose.orientation.y,
            current_pose.pose.pose.orientation.z,
            current_pose.pose.pose.orientation.w);

        /* =====================================================
         * geometry_msgs -> Eigen
         * ===================================================== */

        Eigen::Vector3d position(
            current_pose.pose.pose.position.x,
            current_pose.pose.pose.position.y,
            current_pose.pose.pose.position.z);

        Eigen::Quaterniond q(
            current_pose.pose.pose.orientation.w,
            current_pose.pose.pose.orientation.x,
            current_pose.pose.pose.orientation.y,
            current_pose.pose.pose.orientation.z);

        /* =====================================================
         * 推理
         * ===================================================== */

        camera_coordinates_results_.clear();

        bool infer_ret = (has_pose
                 ? base_detect_infer(img, camera_coordinates_results_, position, q)
                 : base_detect_infer(img, camera_coordinates_results_));

        /* =====================================================
         * 推理失败
         * ===================================================== */

        if (!infer_ret)
        {
            ROS_DEBUG("base_detect_infer failed");

            std::this_thread::sleep_for(
                std::chrono::milliseconds(100));

            continue;
        }

        /* =====================================================
         * 无有效结果
         * ===================================================== */

        if (camera_coordinates_results_.empty())
        {
            ROS_DEBUG("camera_coordinates_results_ empty");

            continue;
        }

        ROS_DEBUG(
            "base_detect_infer finished, result size=%zu",
            camera_coordinates_results_.size());

        /* =====================================================
         * 构造 ROS 消息
         * ===================================================== */

        glassobstacle_detect_msgs::ObjectCameraDetectResultArray msg;

        msg.header.stamp =
            ros::Time::now();

        msg.header.frame_id =
            camera_coordinate_system_flag_;

        for (const auto &r : camera_coordinates_results_)
        {
            glassobstacle_detect_msgs::ObjectCameraDetectResult one;

            convertToMsg(r, one);

            msg.results.push_back(one);
        }

        /* =====================================================
         * 发布检测结果
         * ===================================================== */

        detect_result_pub_.publish(msg);

        ROS_DEBUG(
            "detect_result_pub_ published, size=%zu",
            msg.results.size());

        /* =====================================================
         * 发布可视化图像
         * ===================================================== */

        if (publish_debug_image_)
            publishDebugImage(
                img,
                camera_coordinates_results_,
                msg.header);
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

void BaseDetectNode::publishDebugImage(const cv::Mat &img, const std::vector<ObjectCameraDetectResult> &results, const std_msgs::Header &header)
{
    if (img.empty())
        return;

    // 一定要 clone，不能修改原图
    cv::Mat debug_img = img.clone();

    for (const auto &r : results)
    {
        // ================================
        // 1. 使用像素坐标画框（关键修正点）
        // ================================
        const ObjectTargetBox &box = r.target_box;

        // 合法性保护（防止越界）
        int left = std::max(0, box.left);
        int top = std::max(0, box.top);
        int right = std::min(box.right, img.cols - 1);
        int bottom = std::min(box.bottom, img.rows - 1);

        cv::Point pt1(left, top);
        cv::Point pt2(right, bottom);

        cv::rectangle(
            debug_img,
            pt1,
            pt2,
            cv::Scalar(0, 255, 0), // 绿色框
            2);

        // ================================
        // 【新增】1.1 绘制 mark 轮廓区域
        // ================================
        for (const auto &contour : r.object_contours_mark_point)
        {
            if (contour.empty())
                continue;

            std::vector<std::vector<cv::Point>> draw_contours;
            draw_contours.push_back(contour);

            cv::drawContours(
                debug_img,
                draw_contours,
                -1,
                cv::Scalar(0, 0, 255), // 红色轮廓
                2);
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
            1);
    }

    // ================================
    // 3. OpenCV → ROS Image
    // ================================
    sensor_msgs::ImagePtr img_msg =
        cv_bridge::CvImage(header, "rgb8", debug_img).toImageMsg();

    debug_image_pub_.publish(img_msg);
}

void BaseDetectNode::convertToMsg(
    const ObjectCameraDetectResult &src,
    glassobstacle_detect_msgs::ObjectCameraDetectResult &dst)
{
    dst.prop = src.prop;
    dst.cls_id = src.cls_id;

    dst.coords.clear();

    // // 1️⃣ 先写角点
    // for (const auto& c : src.coords) {
    //     glassobstacle_detect_msgs::CameraCoordinate pt;
    //     pt.x = c.X;
    //     pt.y = c.Y;
    //     pt.z = c.Z;
    //     dst.coords.push_back(pt);
    // }

    // 2️⃣ 再写边缘点
    for (const auto &c : src.add_edge_point_single_pixel_camera_coordinates)
    {
        glassobstacle_detect_msgs::CameraCoordinate pt;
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
    // 15s 热加载一次：留足手动改 cfg 的时间，也避免频繁 IO
    constexpr double kCfgReloadIntervalSec = 15.0;
    ros::Rate rate(1.0 / kCfgReloadIntervalSec);
    bool last_logged_enable = !infer_enable_;

    while (ros::ok() && running_)
    {
        // 1) 定时重读 cfg.txt，刷新存图开关等运行时参数
        if (!base_reload_runtime_config())
        {
            ROS_WARN_THROTTLE(60.0, "base_reload_runtime_config failed");
        }

        // 2) 巡检开关：可选由 cfg 写入，或只跟随系统 rosparam
        const bool ctrl_by_cfg = base_get_glassobstacle_inspection_enable_ctrl_by_cfg();
        if (ctrl_by_cfg)
        {
            const bool cfg_enable = base_get_glassobstacle_inspection_enable();
            nh_.setParam(infer_enable_param_, cfg_enable);
            infer_enable_ = cfg_enable;
        }
        else
        {
            bool param_val = false;
            if (nh_.getParam(infer_enable_param_, param_val))
            {
                infer_enable_ = param_val;
            }
        }

        if (infer_enable_ != last_logged_enable)
        {
            ROS_INFO("%s = %s (%s)",
                     infer_enable_param_.c_str(),
                     infer_enable_ ? "true" : "false",
                     ctrl_by_cfg ? "from cfg.txt" : "from rosparam/system");
            last_logged_enable = infer_enable_;
        }

        rate.sleep();
    }
}

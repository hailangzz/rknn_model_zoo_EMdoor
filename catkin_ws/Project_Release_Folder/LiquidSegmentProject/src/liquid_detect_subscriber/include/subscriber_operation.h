#pragma once

#include <ros/ros.h>
#include <atomic>
#include <sensor_msgs/Image.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

#include <thread>
#include <mutex>
#include <condition_variable>

#include "base_detect_interface.h"
#include <liquid_detect_msgs/ObjectCameraDetectResultArray.h>

class BaseDetectNode
{
public:
    BaseDetectNode(ros::NodeHandle &nh);
    ~BaseDetectNode();

    void create_infer_thread();

private:
    /* ============ ROS 回调 ============ */
    void imageCallback(const sensor_msgs::ImageConstPtr &msg);
    void poseCallback(const geometry_msgs::PoseWithCovarianceStampedConstPtr &msg);

    /* ============ 推理主循环 ============ */
    void inferenceLoop();

    /* ============ ROS 参数监控线程 ============ */
    void rosparamMonitorLoop();

    /* ============ 资源释放 ============ */
    void shutdown();

    void publishDebugImage(const cv::Mat &img, const std::vector<ObjectCameraDetectResult> &results, const std_msgs::Header &header);

    /* ============ ROS ============ */
    ros::NodeHandle nh_;
    ros::Subscriber image_sub_;
    ros::Subscriber pose_sub_;
    const std::string image_sub_topic_ = "camera/color/image_raw";
    const std::string pose_sub_topic_ = "/pose_with_cov";

    /* ============ 推理线程 ============ */
    std::thread infer_thread_;
    std::atomic<bool> running_{true};

    /* ============ 检测功能开关 ============ */
    std::atomic<bool> infer_enable_{false};
    const std::string infer_enable_param_ = "/task_manager/AI/liquid_inspection_enable"; // ROS param 名
    std::thread rosparam_monitor_thread_;                                             // 新增：监控开关参数线程

    /* ============ Pose 缓存（仅用于存图的位姿采样，不影响检测） ============ */
    geometry_msgs::PoseWithCovarianceStamped latest_pose_;
    std::mutex pose_mutex_;
    bool has_pose_ = false;

    /* ============ 图像缓冲 ============ */
    cv::Mat latest_frame_;
    std::mutex frame_mutex_;
    std::condition_variable frame_cv_;
    bool has_new_frame_;
    // ObjectCameraDetectResult camera_coordinates_results_[64]; // 最多存 64 个检测目标的相机坐标值
    std::vector<ObjectCameraDetectResult> camera_coordinates_results_;

    //  新增：检测结果发布器
    ros::Publisher detect_result_pub_;
    const std::string detect_result_pub_topic_ = "/camera_detect/object_camera_coordinates_results";
    // struct → msg 转换函数
    void convertToMsg(const ObjectCameraDetectResult &src, liquid_detect_msgs::ObjectCameraDetectResult &dst);

    // 可视化图像发布器
    ros::Publisher debug_image_pub_;

    // results 始终发布；debug image 可关（多模型同机时避免互抢，不影响控制）
    bool publish_debug_image_;
    const std::string debug_image_pub_topic_ = "/camera_detect/object_camera_coordinates_image";

    // ros下坐标系标志
    const std::string camera_coordinate_system_flag_ = "color_camera_optical_link";
};

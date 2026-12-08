# 玻璃障碍物离线可视化

与 `yolov8_glassobstacleSegmentProject` 使用同一套 RKNN 分割推理代码，差别是：

- 从板端指定目录批量读图（不接 ROS）
- 只把 **检测框 + mark 轮廓** 画到图上
- mark 后处理对齐 Carpet：`extract_seg_mask_contours` → `filter_mask_contours` → `smoothContourOuterOnly`
- 保存到指定输出目录

## 配置 `config/cfg.txt`

```text
input_images_dir=/home/robot/share/AI_Program/glassobstacleOfflineVis/images_in
output_images_dir=/home/robot/share/AI_Program/glassobstacleOfflineVis/images_out
score_threshold=0.53f
model_path=./model/xxx.rknn
```

## 编译

在 `rknn_model_zoo_EMdoor` 根目录：

```bash
./build-linux-my-interface.sh -t rk3588 -a aarch64 -d yolov8_glassobstacleOfflineVisProject
```

## 板端运行

```bash
# 把待测图放到 input_images_dir
mkdir -p /home/robot/share/AI_Program/glassobstacleOfflineVis/images_in
mkdir -p /home/robot/share/AI_Program/glassobstacleOfflineVis/images_out

# 在安装目录下
./rknn_glassobstacle_offline_vis ./config/cfg.txt
```

输出文件名：`原名_vis.jpg`

> 注意：`model/` 下必须是真实 `.rknn` / label 文件。若打包时只有软链接，板端会出现 `fopen fail` / `invalid RKNN_MAGIC`。

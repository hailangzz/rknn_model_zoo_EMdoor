# 玻璃障碍物离线可视化

批量读取板端指定目录图片，推理并绘制 **检测框 + mark**。

**流水线**：

1. mark 解码对齐 `examples/yolov8_seg_glassobstacle`（`PROTO 160` + 合并 mask）
2. 每个目标框内连通域过滤：只保留主 mark，去掉小误检块
3. **col-maxy 下边缘提取**（最优方案）：ROI 开闭运算 → 最大连通域 → 按列 max-y → 中值滤波 → 可选 Huber 直线拟合；质量差回退框底边
4. 可视化输出：**下边缘线（青色）+ 检测框**，不再画整块 mark

可调参数（`cfg.txt`）：

```text
bottom_line_sample_step_px=2
bottom_line_median_k=5
bottom_line_fit_straight=true
bottom_line_fit_sample_num=8
```

## 配置 `config/cfg.txt`

```text
model_path=./model/xxx.rknn
input_images_dir=/home/robot/share/AI_Program/glassobstacleOfflineVis/images_in
output_images_dir=/home/robot/share/AI_Program/glassobstacleOfflineVis/images_out
```

> 置信度阈值使用 example 内置 `BOX_THRESH=0.55`（与官方 demo 一致）。

## 编译

在 `rknn_model_zoo_EMdoor` 根目录：

```bash
./build-linux-my-interface.sh -t rk3588 -a aarch64 -d yolov8_glassobstacleOfflineVisProject
```

## 板端运行

```bash
mkdir -p /home/robot/share/AI_Program/glassobstacleOfflineVis/images_in
mkdir -p /home/robot/share/AI_Program/glassobstacleOfflineVis/images_out

./rknn_glassobstacle_offline_vis ./config/cfg.txt
```

输出：`原名_vis.jpg`

> `model/` 下必须是真实 `.rknn` / label 文件，不要只拷软链接。

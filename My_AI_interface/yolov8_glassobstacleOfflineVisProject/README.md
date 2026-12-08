# 玻璃障碍物离线可视化

批量读取板端指定目录图片，推理并绘制 **检测框 + mark**。

**mark 解码对齐** `examples/yolov8_seg_glassobstacle`（官方正确接码）：

- `PROTO 160×160`
- `matmul → resize → crop_mask → all_mask_in_one → seg_reverse`
- 每个目标框内连通域过滤：只保留主 mark（最大块，及 ≥35% 主体面积的次大块），去掉其余小误检
- 像素级半透明叠加合并 mask，再画框（与 example `main.cc` 一致）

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

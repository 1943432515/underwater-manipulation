# BlueROV2 + Reach Alpha 5 端到端演示

## 新碰撞模型：第 49 轮

[播放 29 秒视频](trial49_full_cycle_demo.webm)。视频开头绘制同轮车辆位置命令与 Gazebo 真值的往返轨迹；随后播放保留的机载仿真相机帧，展示目标接近、视觉锁定、夹爪搬运和释放。两个片段都经过加速，标注了仿真时间。阶段文字根据记录器接收事件的时间匹配；释放后 2 秒误差 2.51 mm 来自独立真值评估。**这是遥测加机载相机视角，不是 Gazebo 外部全景录像。**

原始数据、完整轨迹及验证范围见[第 49 轮记录](../integrated_trial_49/README.md)。[视频清单](trial49_demo_manifest.json)保存视频、渲染器及源归档的 SHA-256。可在本目录使用 Python 3、OpenCV、NumPy 和支持 VP8 的视频后端重新生成：

```bash
trial_dir="$(mktemp -d)/trial49"
mkdir -p "$trial_dir"
python3 -m zipfile -e ../integrated_trial_49/raw_records.zip "$trial_dir"
python3 render_trial28_camera_demo.py --trial "$trial_dir" \
  --output /tmp/trial49_full_cycle_demo.webm \
  --title "BlueROV2 + Reach Alpha 5 | Trial 49"
```

## 历史演示：第 28 轮

[播放 37.7 秒旧版视频](trial28_full_cycle_demo.webm)。此视频对应早期模型，原始数据与验收条件见[第 28 轮记录](../integrated_trial_28/README.md)。

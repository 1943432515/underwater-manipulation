# 第 28 轮端到端演示

[播放 37.7 秒视频](trial28_full_cycle_demo.webm)

视频开头使用车辆位置命令和 Gazebo 真值记录绘制往返轨迹。随后播放同一轮保留的仿真相机帧，展示视觉锁定、夹爪搬运和释放。两个片段均加速播放，并分别标记仿真时间。相机画面的阶段文字按记录器接收事件的时间匹配。

视频中的释放误差来自独立真值评估。原始数据和验收条件见[第 28 轮记录](../integrated_trial_28/README.md)。

在本目录中可用 Python 3、OpenCV、NumPy 和支持 VP8 的 OpenCV 视频后端重新生成。先将第 28 轮归档复制到临时目录，再解压其中的 `raw_records.zip`。

```bash
trial_dir="$(mktemp -d)/trial28"
cp -r ../integrated_trial_28 "$trial_dir"
python3 -m zipfile -e "$trial_dir/raw_records.zip" "$trial_dir"
python3 render_trial28_camera_demo.py --trial "$trial_dir" --output /tmp/trial28_full_cycle_demo.webm
```

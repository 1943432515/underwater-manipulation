# 带源时间戳的视觉误差诊断

本机 ros_gz_bridge 官方转换头文件确认支持 gz.msgs.Pose→geometry_msgs/PoseStamped。另建单向诊断桥接，保留 Gazebo 模型位姿源时间戳，不向 detected_object_pose 或任务控制输入真值。

启动 `ros2 launch bluerov2_description perception_truth_bridge.launch.py`，使用仿真相同的 ROS_DOMAIN_ID、GZ_PARTITION。机器人和相机需已运行。随后执行：

```bash
ros2 run bluerov2_description audit_detection_sync.py --seconds 6 --output /tmp/new_detection_audit.json
```

工具对唯一图像时间戳的视觉检测使用该采集时刻 TF 转换到 world，匹配最近的真值源时间戳，默认最大偏差 5 ms。真值 frame_id=ocean 在此 Gazebo 世界代表 world 坐标（已用已知 world 生成坐标核对）；其他真值帧拒绝。输出已存在时拒绝覆盖，没有配对数据时保存计数并失败退出。

## 已执行检查

- 释放后当前场景：没有收到视觉检测，保存空样本结果。没有以旧检测或真值替代感知输入。
- 恢复机械臂初态并重生目标到 world (1.54,0.10,-1.15) m：29 条检测回调，2 条重复时间戳；22 组有效配对；最大实际源时间差为 0。误差中位数约 14.58 mm，均值约 14.31 mm，最大约 14.98 mm。另有 2 条未配对和 3 条 TF 不可用记录。
- 一个样本：视觉 world (1.526804,0.096925,-1.145294) m，对应真值 (1.54,0.10,-1.15) m，误差约 14.34 mm。

该误差在任务执行前就存在，支持感知定位偏差是该位置放置误差的来源之一；不证明其他误差不存在，也不证明全部 15.8 mm 放置误差来自视觉。接下来检查已知尺寸球体投影、图像位置与直径估计，使用相同时间戳数据验证。

这一诊断只在一个初始位置采样，不能视为全视野精度标定。原始样本和空样本结果随本目录保存。

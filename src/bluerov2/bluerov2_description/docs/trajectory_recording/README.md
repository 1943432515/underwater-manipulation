# 下一轮物理取放的轨迹证据记录

取放节点新增 ROS 参数 `trajectory_record_path`，默认为空，不改变已有任务动作。启用时，节点在每个 MoveIt 规划动作前把完整动作请求及当时的规划场景写入 JSONL；动作返回后写入完整结果，包括规划轨迹、可用的执行轨迹和起始附着物体状态。限时抓取接近使用独立的 `ExecuteTrajectory`，它的请求与结果另行记录。每条事件单独写入并关闭文件，失败尝试也保留已发出的请求。指定路径若已存在，任务启动即报错，避免混入另一轮数据。

`run_physical_with_trajectory_evidence.py` 包装现有的第 46 轮物理评估运行器，自动把记录路径设为新输出目录里的 `motion_trajectories.jsonl`。运行器结束后，包装器核对请求和结果成对、至少有一条非空的放置轨迹、抓取轨迹执行成功、放置规划场景包含附着目标球；成功但无轨迹点的零位移规划会单独计数，并写出 `motion_evidence_manifest.json`（含记录文件 SHA-256 和事件计数）。原有运行器仍负责相机、接触、真值与释放验收。包装器启动前核对 `--revision` 与实际 Git HEAD 一致、已跟踪文件无未提交改动，并确认 ROS 实际加载的 BlueROV2 与 Reach 描述文件来自该工作树；清单记录关键文件的 SHA-256。包装器复用原流程，**不会使新模型与第 46 轮属于同一冻结版本**；新一轮仍须记录运行参数。

Gazebo 当前保持关闭，因此尚未运行新的端到端试验。已完成的无仿真检查：`test_trajectory_recording.py` 在真实 ROS 消息对象上验证请求、场景和轨迹能够写成 JSONL；`test_motion_evidence_audit.py` 验证包装器会拒绝缺失附着物体证据的记录；独立 MoveIt 场景完整消息的 JSON 序列化结果见 `scene_serialization_probe.json`。这些检查不能代替运行时日志或执行轨迹验证。

以后重新启动正常仿真世界并完成航行/定点保持后，可在新的输出目录运行：

```bash
source /opt/ros/jazzy/setup.bash
source ~/bluerov2-clean.lBrvppQj/install/setup.bash
python3 src/bluerov2/bluerov2_description/docs/trajectory_recording/run_physical_with_trajectory_evidence.py \
  --package ~/underwater_ws_gitlab_snapshot/src/bluerov2/bluerov2_description \
  --output-dir ~/new_physical_trial/manipulation \
  --revision "$(git rev-parse HEAD)" \
  --target-world-xyz 1.54 0.05 -1.15
```

示例须从仓库根目录执行，输出目录不能预先存在。下一轮还需要保存仿真启动参数和当前 Xacro、MoveIt 配置哈希，并用新模型完成完整取放验收。

# 同版本三位置评估批次

run_frozen_evaluation.py 顺序执行第 7/8/9 轮，目标 world x=1.54、z=-1.15，y 分别为 0.05、0.10、0.00 m。每轮固定机械臂初态、目标放置 base_link (0.55,0.20,-0.12) m、90 度滚转和当前精度预算。

启动时记录机器人脚本、URDF、SRDF 和 IK 配置哈希，以及操作者提供的 robot-revision 标签。每个新试验前重新检查哈希，发现变化停止。revision 是提供的版本标签，哈希才是实际文件证据。

每轮独立保存 reset.txt、mission.txt、truth.json、summary.json 和最终 scene_audit.json。只有复位通过、任务退出 0、记录到附着后释放、最终场景无附着物且有 world 目标，才标 workflow_completed。第一轮失败或独立证据缺失则停止后续复位，保留现场。失败时观察器可能没有完整真值文件，须结合 manifest 和日志判断，不填造释放误差。

输出目录必须为新目录，禁止覆盖已有批次。用法：

```bash
ros2 run bluerov2_description run_frozen_evaluation.py --output-dir /tmp/new_frozen_batch --robot-revision YOUR_REVISION
```

必须 source ROS/工作区，并设置与仿真相同的 ROS_DOMAIN_ID、GZ_PARTITION。脚本不会启动仿真、加载模型或修改这些环境值。运行期间不能再并发发送复位或机械臂任务。

批次仍沿用持续运行的 Gazebo 世界；只复位机械臂和球，不保证底盘速度、水体状态或随机规划器种子完全一致。真值 Pose 无源时间戳，按接收时间配对。流程完成标记不等于摩擦抓持证明，也不替代放置精度判定。

首次实际批次已完成：第 7/8/9 轮均完成流程，结果与原始数据见 frozen_batch_01/README.md。真实放置误差存在差异，不能把流程完成等同于估计门槛下的真实精度保证。

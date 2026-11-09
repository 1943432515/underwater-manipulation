# MoveIt 专用外置部件碰撞代理

`bluerov2.xacro` 的 `planning_collision_proxies` 默认为 `false`。Gazebo 和机器人状态发布器仍使用原来的几何；`moveit_planning_launch.py` 单独设为 `true`，为六个推进器和 Ping360 声呐增加七个碰撞圆柱。夹爪推杆仍是 1 mm 的透明占位链接，不把它解释为实体推杆。此改动仅影响 MoveIt 的规划模型；未来若要模拟外置部件的物理接触，须另行设计 Gazebo 碰撞模型。

## 尺寸依据

`measure_collada_bounds.py` 读取项目的 Collada 网格顶点，考虑文件声明的单位、视觉场景变换矩阵和 Xacro 网格缩放，输出 `collada_effective_bounds.json`。两种推进器网格的 X 范围约为 −12 至 +18 mm，绕 X 轴的最大半径约为 38.1 mm。规划圆柱中心 X = 3 mm、长 40 mm、半径 45 mm，覆盖所测网格并留出余量。声呐缩放后横向宽约 77 mm、高约 83 mm；圆柱半径 40 mm、高 90 mm，沿用其视觉原点 Z = −22 mm。这些尺寸只是在上述导入变换假设下的几何代理，不能代替渲染器中的实测碰撞距离。

## 已完成的离线检查

- `verify_planning_proxies.sh` 分别渲染默认和规划模式 URDF，`check_urdf` 均通过；除七个新增碰撞元素外，机器人模型其余 XML 元素一致。
- 独立 ROS 域里临时启动 MoveIt，不启动 Gazebo。`run_planning_proxy_probe.sh` 从归档试验 46–48 的原始 ZIP 读取关节反馈，按每 50 条一条及各阶段首条抽样，以 `/check_state_validity` 查询机械臂规划组。317 个查询均有效：第 46、47、48 轮分别为 93、99、125 个。服务结束后已退出。
- `probe_attached_payload.py` 从各轮任务日志提取实测球心在 `alpha5_m1_link` 中的偏移，用与任务相同的 15 mm 球体和触碰链接重放全部 2,204 个搬运反馈点，并检查 2,195 个相邻反馈点的关节空间中点。4,399 次查询均有效。半径 0.5 m 的附着球体正控被 MoveIt 判为碰撞，确认服务没有忽略附着体。细节见 `attached_payload_probe.json`。
- MoveIt 启动日志不再报告声呐和推进器缺少碰撞几何；仍报告透明占位推杆。第一组 317 次查询未附着目标球，第二组 4,399 次查询附着了目标球，但都没有仿真世界物体，也不是实际保存的 MoveIt 规划轨迹。关节空间中点是合成状态，不能证明采样间隔中的真实路径或 Gazebo 物理接触安全。

## 复现

先在 WSL 中 `source /opt/ros/jazzy/setup.bash` 和项目的 `install/setup.bash`，进入本目录：

```bash
bash verify_planning_proxies.sh
ROS_DOMAIN_ID=86 bash run_planning_proxy_probe.sh
ROS_DOMAIN_ID=86 MOVEIT_PROBE_SCRIPT=$PWD/probe_attached_payload.py MOVEIT_PROBE_OUTPUT=$PWD/attached_payload_probe.json bash run_planning_proxy_probe.sh
```

后两条命令会短暂启动 MoveIt，自动退出，不启动 Gazebo。若 ROS 域 86 已被其他程序使用，设置另一个空闲的 `ROS_DOMAIN_ID`。两个 JSON 文件保留逐点查询结果。下一阶段需要在新规划模型下重新运行完整轨迹及端到端任务，记录运行时规划场景和路径有效性。

# MoveIt 碰撞模型与证据边界（冻结试验 46–48）

三轮启动日志均报告以下八个可视链接没有碰撞几何：`bluerov2/alpha5_push_rod`、`bluerov2/sonar`、`bluerov2/thruster1` 至 `thruster6`。其中推杆是 1 mm 透明占位链接；声呐和六个推进器具有可视网格，但 MoveIt 不会用这些链接本身检查碰撞。艇体 `base_link` 有一个箱形碰撞代理，不能仅凭它证明每个外置部件均被覆盖。

`scene_audit.json` 仅在释放后约一秒查询目标真值与规划场景，显示目标回到世界对象列表且不再附着；它不包含抓取和搬运过程中逐时刻的碰撞状态。`moveit.log` 中没有 `ValidateSolution` 拒绝或已记录的碰撞对，表示当时的规划模型没有报告这些事件，不能证明真实网格间全程无接触。归档接触记录主要用于目标球与夹爪的物理接触确认，不是所有机器人部件之间的碰撞覆盖。

从 [MoveIt 2 Jazzy 的 MoveGroup 实现](https://github.com/moveit/moveit2/blob/jazzy/moveit_ros/move_group/src/default_capabilities/move_action_capability.cpp)可见，规划并执行请求会清除外部提供的起始关节状态并采用当前机器人状态。当前任务在抓取后使用此模式执行放置；限定时间内的抓取接近才使用单独规划、再执行的模式。因此，不能仅根据任务节点将 `start_state` 赋值这一行断言搬运规划会丢失已附着物体。实际仍需用完整规划场景及轨迹记录验证。

声呐 `sensors.xacro` 的网格标签后原有多余的 `/>` 文本已修正，离线 `xacro` 渲染及 ROS `check_urdf` 通过。此改动没有给声呐或推进器添加碰撞代理，也未重新运行 Gazebo。

已根据网格尺寸加入默认关闭、仅由 MoveIt 启用的[七个碰撞代理](planning_collision_proxies/README.md)，并完成离散关节状态的离线有效性查询。仍需在新规划模型下重跑完整轨迹与端到端验收，特别检查目标球附着期间的规划场景。此前的 3/3 结论仍只适用于原冻结模型和既定任务门槛，不能作为新模型或完整网格避碰验证。

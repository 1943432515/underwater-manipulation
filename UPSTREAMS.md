# 上游来源和导入基线

此仓库把多个 ROS 源码仓库整理为一个便于复现和回滚的工作区快照。每个目录包含导入时的工作树内容，包括当时尚未提交的本地修改；下表的提交号记录对应上游仓库的基线 HEAD。

| 工作区目录 | 上游仓库 | 基线提交 |
|---|---|---|
| src/auv_control | https://github.com/CentraleNantesROV/auv_control | 45356fe |
| src/bluerov2 | https://github.com/CentraleNantesROV/bluerov2 | dd7111b |
| src/reach_ros2 | https://github.com/Robotic-Decision-Making-Lab/reach | 5e37b9d |
| src/thruster_manager | https://github.com/CentraleNantesROV/thruster_manager | 4623666 |
| src/localization_msgs_tools | https://github.com/oKermorgant/localization_msgs_tools | 73ffbb9 |

上传前后请保留各包中的原许可证和版权声明。此仓库的后续提交用于跟踪整个工作区的改动，不会自动向上述上游仓库推送。

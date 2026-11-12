# BlueROV2 水下机械臂取放仿真

这是 ROS 2 Jazzy + Gazebo Harmonic 下的 BlueROV2 与 Reach Alpha 5 水下机械臂仿真工作区源码快照。当前包含机器人描述、推进器/控制相关包、机械臂模型、视觉目标检测、MoveIt 规划场景同步，以及自动抓取与放置节点。

## 环境

- Ubuntu 24.04（WSL2）
- ROS 2 Jazzy
- Gazebo Sim 8（Harmonic）
- MoveIt 2

## 编译

    source /opt/ros/jazzy/setup.bash
    cd ~/underwater_ws
    mapfile -t sim_packages < <(colcon list --base-paths src --packages-up-to bluerov2_description --paths-only)
    rosdep install --from-paths "${sim_packages[@]}" --ignore-src -r -y --rosdistro jazzy
    colcon build --symlink-install --packages-up-to bluerov2_description
    source install/setup.bash

上面的命令在 Bash 中执行，按包清单安装仿真依赖。需要独立使用 Reach 实机或 IP 相机时，再按对应包的说明安装依赖。

修改 BlueROV2 描述包后可重新执行：

    colcon build --symlink-install --packages-up-to bluerov2_description
    source install/setup.bash

## Gazebo 放置区域方框

默认 `ocean` 场景在 world `(1.55, 0.20, -1.12)` m 画出青色空心方框，尺寸为 8 × 8 × 6 cm。中心对应艇体保持在 默认 world `(1.0, 0.0, -1.0)` m 时，取放节点的球心目标 `bluerov2/base_link` `(0.55, 0.20, -0.12)` m。方框是纯视觉模型，没有碰撞体，不会承托或吸住小球；任务是否成功仍以球心误差的独立真值记录为准。

启动 `ros2 launch bluerov2_description world_launch.py gui:=true` 即可看到方框。修改艇体作业位姿或取放节点的 `place_position` 时，应同步调整 `urdf/demo_world.sdf` 中 `place_target_marker` 的世界坐标。方框只表示默认演示任务的放置区域，不会自动跟随参数变化。

## 启动旧版逻辑附着演示

终端 1：

    source /opt/ros/jazzy/setup.bash
    source ~/underwater_ws/install/setup.bash
    ros2 launch bluerov2_description stable_underwater_launch.py gui:=true spawn_test_target:=true use_vision_target:=true

终端 2：

    source /opt/ros/jazzy/setup.bash
    source ~/underwater_ws/install/setup.bash
    ros2 launch bluerov2_description moveit_planning_launch.py

终端 3（运行一次自动取放）：

    source /opt/ros/jazzy/setup.bash
    source ~/underwater_ws/install/setup.bash
    ros2 run bluerov2_description autonomous_pick_place.py --ros-args -p ik_wrist_roll_seed:=1.57079632679

抓取节点会使用视觉目标位姿和 TF；到达 grasp 位姿后还会检查目标相对夹爪的位置，必要时做最多三次半步纠偏。目标仍超出 4 cm 容差时，节点会在闭爪和 attach 前停止，避免把 Gazebo 的逻辑附着误当成成功抓取。

## 物理接触抓取与端到端评估

[第 49 轮新模型端到端演示视频](src/bluerov2/bluerov2_description/docs/demo/README.md)展示车辆往返遥测及同轮机载相机画面。

[物理取放评估报告](src/bluerov2/bluerov2_description/docs/physical_evaluation_report.md)汇总试验方法、通过轮次、失败阶段及精度指标。

用以下流程运行独立的集成试验。Gazebo 中的夹爪靠双侧接触夹持球体。运行器会启动新的无界面水下世界，校验车辆往返和相机倾角，复位机械臂与目标，再执行视觉定位、MoveIt 规划、搬运及释放。

将本仓库的 `main` 分支检出为 WSL 工作区，在仓库根目录完成上面的编译步骤。以下以 `~/underwater_ws` 为检出位置。为每次试验使用未占用的 ROS 域、Gazebo 分区和全新的输出目录。

```bash
cd ~/underwater_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
pkg="$PWD/src/bluerov2/bluerov2_description"
tools="$pkg/docs/integrated_trial_45"
python3 "$tools/run_vehicle_trim_fixture.py" \
  --package "$pkg" --output-dir "$PWD/physical_y005_run01" \
  --ros-domain-id 183 --partition physical_y005_run01 \
  --revision "$(git rev-parse --short HEAD)" \
  --target-world-xyz 1.54 0.05 -1.15 --camera-tilt 0.147 \
  --grasp-correction-gain 0.75 --jaw-open-angle 0.42
```

复现横向水流条件时，在相同目标和参数下额外加入 `--water-current-xyz 0 0.1 0`。运行器保存 ROS 桥接连通性与水流交付摘要，评估器在有水流配置时要求该摘要通过。

复现相机噪声条件时，在相同目标和参数下额外加入 `--camera-noise-stddev 0.03`。用该试验目录中的图像和 `measure_camera_background_noise.py` 可比较接近前保留的原始画面。

需要在 Gazebo 窗口观看完整取放时，可改用 `docs/trajectory_recording/run_integrated_with_trajectory_evidence.py` 并传入 `--gui --linger-seconds 120`；其余目标、相机、夹爪、ROS 域和分区参数沿用上例。运行器会在成功后保留窗口两分钟，并在退出时关闭自己启动的进程。GUI 会增加渲染负载，仍须查看本轮的 `analysis.json` 判断验收。

查看输出目录中的 `analysis.json`。其中 `integrated_pass` 汇总车辆往返、作业期间保持、视觉锁定和释放验收。释放验收读取独立真值、夹爪双侧接触、Gazebo 附着事件和最终规划场景。每轮使用相同的控制参数，分别保存成功与失败记录。将各轮目录一起传给 `summarize_integrated_batch.py` 可比较不同目标坐标，脚本会按任务和复位代码哈希、参数及启动配置分组。

- [第 28 轮通过记录](src/bluerov2/bluerov2_description/docs/integrated_trial_28/README.md) 的目标横坐标为 y = 0.05 m，释放后 2 秒的误差为 2.76 mm。
- [第 29 轮复位中断记录](src/bluerov2/bluerov2_description/docs/integrated_trial_29/README.md) 的目标横坐标为 y = 0.10 m。它在初始场景读取时中断。后续版本为该读取加入了有限重试。

## 仓库说明

- src/ 包含当前工作区源码快照及本项目对上游代码的修改。
- UPSTREAMS.md 记录各源码仓库的上游地址和导入时的基线提交，便于追溯。
- build/、install/、log/ 不纳入 Git；它们可以通过 rosdep 和 colcon 重新生成。
- 各 ROS 包原有的许可证文件保留在对应目录中。

本快照不包含 ROS 构建产物或运行时缓存；筛选后的仿真日志和原始记录以评估归档形式保留在 `docs/` 中。

## 当前验证状态

冻结的原碰撞模型在第 46–48 轮同条件试验中完成 3/3 次物理接触取放。新加入的 MoveIt 外置部件碰撞代理已在[第 49 轮](src/bluerov2/bluerov2_description/docs/integrated_trial_49/README.md)完成一次固定条件的 Gazebo 端到端物理取放验收。该轮保存了完整规划场景与轨迹；独立 MoveIt 回放检查了 998 个轨迹点和 992 个关节中点，均有效。新模型另在预先冻结的[第 50–52 轮同条件批次](src/bluerov2/bluerov2_description/docs/evaluation/proxy_frozen_batch_50_52_README.md)完成 3/3 次独立重启验收；另外三个预声明的[单因素变化试验](src/bluerov2/bluerov2_description/docs/evaluation/proxy_variations_53_55_README.md)分别改变目标横向位置、相机噪声和横向水流，各完成一次整体验收；每个变化条件仍只有一次试验。[完整轨迹记录入口](src/bluerov2/bluerov2_description/docs/trajectory_recording/README.md)可用于后续试验。

已从固定初始状态连续完成一轮视觉抓取、搬运和释放。详见 `src/bluerov2/bluerov2_description/docs/full_cycle_validation.md`，包括独立真值误差及验证范围。该结果尚不代表多轮成功率。

重复当前固定单球试验前可执行 `ros2 run bluerov2_description reset_pick_place_trial.py`；等待其退出成功，再启动任务，避免与复位轨迹并发。复位会将机械臂置于固定关节状态，并将试验球重生在 world (1.54,0.05,-1.15) m。

任务使用独立 `alpha5_grasp` 链直接求解 `alpha5_grasp_center`，并对 IK 解做 FK 与碰撞校验；放置使用经实际附着球心检查的关节目标。

## 重复与位置变化评估

前六轮完整流程尝试（含失败）已记录，条件、版本与误差见 `src/bluerov2/bluerov2_description/docs/repeatability/README.md` 和 `trials.csv`。三种目标横向位置在不同迭代版本中分别完成过流程，尚未证明最终版本的稳定成功率。

复位现会确认 Gazebo 实体消失/重建、新真值及新视觉输入；请使 `GZ_PARTITION` 与当前仿真一致。目标坐标可用 `--ros-args -p target_world_xyz:="[1.54, 0.00, -1.15]"` 指定。放置 IK 采用较小误差预算，实际释放仍由原 6 mm 估计球心门槛约束。

同版本冻结批次第 7/8/9 轮在三个横向位置均完成流程，真实释放误差分别约 8.5、15.8、2.9 mm；原始真值、日志、哈希核验与耗时见 `src/bluerov2/bluerov2_description/docs/frozen_batch_01/README.md`。每个位置在本批次只有一次试验，不代表长期成功概率。

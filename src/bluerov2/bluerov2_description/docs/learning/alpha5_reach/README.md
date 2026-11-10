# Alpha 5 离线局部到达实验（初步）

本实验从集成 BlueROV2 + Reach Alpha 5 的 URDF 读取四个关节及限位，固定艇体基座，训练机械臂末端 `bluerov2/alpha5_contact_center` 到达可达目标。它是运动学代理任务：没有水动力、碰撞、相机、接触、夹爪闭合、物体搬运或 Gazebo。下表不能解释成水下抓取成功率。

## 依据与设置

- `alpha5_integrated_frozen.urdf`：由项目的 `bluerov2.xacro` 用 `hull_cog_x:=-0.0135` 渲染，SHA-256 `f593ed44c62659d13802cff2e07d81570643aae42f81be76d5b3ea9d414e0487`。
- 初始及目标关节中心取自归档的集成试验 46 的视觉锁定与闭合阶段；目标关节在此中心附近均匀扰动后通过正向运动学生成。不同任务目标仍相当接近，不能代表整个工作空间。
- 每步最多改变每关节 0.08 rad；80 步上限；末端距离 ≤3 mm 算成功。
- 训练种子 0–31，独立测试种子 1000–1039。解析 IK 和学习策略评估使用同一 40 个目标。
- Python 3.12、NumPy 1.26.4、SciPy 1.11.4、Gymnasium 1.4.0。Gymnasium `check_env` 通过。
- `validate_alpha5_fk.py` 对归档试验 46–48 的预抓取和抓取阶段验证正向运动学；六个末端位置与规划值之差均小于 2 mm。这是运动学一致性检查，不能验证接触模型。
- `audit_frozen_arm_feedback.py` 读取同三轮接触记录中的实际关节反馈，分别检查 4282、4555、5873 个目标采样行。四个运动关节在这些离散采样点均位于 URDF 位置限位内，时间戳没有重复或倒退；详见 `alpha5_frozen_feedback_audit.json`。采样反馈不能证明采样间隔内的连续轨迹或碰撞安全。

| 方法 | 测试成功数 | 末端距离中位数 | 步数中位数 |
| --- | ---: | ---: | ---: |
| 阻尼最小二乘位置 IK | 40/40 | 0.364 mm | 12 |
| 线性策略 ARS，24 轮 | 11/40 | 7.631 mm | 80 |

当前解析 IK 明显优于这个初步学习策略。学习实验只说明接口与训练流程可运行；进一步提高策略、加入碰撞和接触、再接入 Gazebo 进行真实集成评估仍待完成。

## 复现

在 WSL Ubuntu 24.04 中安装 `python3.12-venv`，建立独立虚拟环境并安装 Gymnasium；NumPy 和 SciPy 可通过 `--system-site-packages` 使用 ROS 系统环境中的版本。

```bash
sudo apt install python3.12-venv
python3 -m venv --system-site-packages ~/underwater_rl_venv
~/underwater_rl_venv/bin/python -m pip install 'gymnasium>=1.0,<2'
cd src/bluerov2/bluerov2_description/docs/learning/alpha5_reach
~/underwater_rl_venv/bin/python evaluate_alpha5_reach.py --urdf alpha5_integrated_frozen.urdf --output /tmp/alpha5_reach_dls.json
~/underwater_rl_venv/bin/python train_alpha5_ars.py --urdf alpha5_integrated_frozen.urdf --output /tmp/alpha5_reach_ars.json
```

`alpha5_reach_dls_40.json` 和 `alpha5_reach_ars_40.json` 是本次固定条件原始结果。`alpha5_fk.py` 从 URDF 逐关节计算齐次变换；`alpha5_reach_env.py` 实现 Gymnasium `reset`/`step` 接口。ARS 脚本只使用训练种子计算更新；测试集用于报告，未用测试表现挑选权重。

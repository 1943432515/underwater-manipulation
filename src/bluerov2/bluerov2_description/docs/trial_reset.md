# 固定条件试验复位

执行 `ros2 run bluerov2_description reset_pick_place_trial.py`，使用与仿真相同的 ROS_DOMAIN_ID。只用于当前单球仿真试验。

确认 MoveIt 无附着物后，打开夹爪，直接发送机械臂复位轨迹并等待 FollowJointTrajectory action 成功终态，再检查关节状态，最后重生 carry_sphere_test 以清零速度。固定关节 [0,3,-1.57,0.01]，固定 world 球心 [1.54,0.05,-1.15] m。

与旧临时脚本相比，不再修改保持节点的 arm_positions 参数来间接启动动作，避免排队的保持轨迹抢占 MoveIt。超时会请求取消，不进入重生步骤。运行期间不得同时启动新的规划任务。

真实运行已完成 action 终态及关节检查并输出 RESET_OK。之前一轮完整任务的预抓取规划成功，但被旧间接复位指令抢占（控制器提示 Current goal preempted by new incoming action，MoveIt -4）；因此该轮不能用来评价新抓取中心运动精度或可见性。

复位成功不等同于端到端任务通过，后续仍需重跑取放。

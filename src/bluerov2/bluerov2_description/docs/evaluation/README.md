# 冻结版本同条件重复试验

第 46–48 轮在同一独立 ROS 2 安装、模型与任务代码、归档的第 45 轮运行器和评估器下，分别启动新的无界面 Gazebo 世界。目标、相机、夹爪、控制参数、水流和噪声配置相同；ROS 域、Gazebo 分区和输出目录各不相同。三轮均通过整体验收。该 3/3 只描述此次小批量固定条件试验。

- `frozen_batch_46_48_manifest.json` 在第 46 轮前创建，记录 Git 版本、运行器与关键源文件哈希和预定三轮条件。每轮归档也有一份相同清单和运行后检查日志。
- `frozen_batch_46_48_summary.json` 逐轮核对任务、复位、航行、相机记录和条件的一致性，并列出各项结果。
- `batch_summary_30_48.json` 保留研发历程的全部 19 次尝试；其中的 14 次通过不能与本批 3/3 混为固定版本的成功率。
- `frozen_batch_46_48_archive_check.log` 是 ZIP CRC、SHA-256、两份归档副本和严格分组检查的结果。
- `freeze_repetition_batch.py`、`summarize_frozen_batch.py`、`verify_frozen_archives.py` 是对应的复算脚本。`run_frozen_trial.original.sh` 保存本机执行命令，仅供追溯；迁移到其他机器时需修改 WSL 工作区和独立安装目录。

逐轮配置、日志和原始记录在 `../integrated_trial_46/`、`../integrated_trial_47/`、`../integrated_trial_48/`。归档 ZIP 中保留相机帧、接触和目标真值；`hashes.json` 列出目录内文件的 SHA-256。

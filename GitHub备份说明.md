# gongchuang-robot-stm32 公开协作与备份说明

项目名称：工创赛STM32机器人固件。当前用户指定的GitHub仓库为 `https://github.com/whw2861425-hash/-`；用户选择暂时保留实际仓库名 `-`。

2026-11-02用户已明确改为公开上传，供其他人共同调试，不再要求Private。使用当前Public仓库上传；项目说明名为 `gongchuang-robot-stm32`，实际仓库名暂保留 `-`。最终执行状态见本地 `backups/backup_status.json`。

## 本地备份

- 代码、工程、驱动、测试输入、原始历史数据、报告与归档纳入Git。
- 可重建的Keil对象、主机测试EXE、Python缓存及本地工作流状态不纳入。
- 当前新布局版的匹配 HEX、AXF、MAP 及构建日志保存在 [firmware_4bf561d6.zip](tests/chassis_reorientation_20261106/firmware_4bf561d6.zip)。此前同日旧轮位版见 [firmware_5e634acf.zip](tests/imu_odometry_only_20261106/firmware_5e634acf.zip)，11-03 横移候选版见 [firmware_39928a3d.zip](tests/lateral_vcp_20261103/firmware_39928a3d.zip)，11-02 接收恢复修复版见 [firmware_3c6d6419.zip](tests/communication_review_20261102/firmware_3c6d6419.zip)。
- `backups/gongchuang-robot-stm32-20261102.bundle` 为离线Git备份，不纳入自身提交。用 `git bundle verify` 验证；需要恢复时执行 `git clone <bundle完整路径> <新目录>`。

## 公开协作

仓库地址：[whw2861425-hash/-](https://github.com/whw2861425-hash/-)。克隆后先读 `当前状态与下一步.md`、`AGENTS.md` 和 `通信问题复盘_20261102.md`，再开始修改。

```powershell
git clone https://github.com/whw2861425-hash/-.git gongchuang-robot-stm32
cd gongchuang-robot-stm32
git switch -c debug/your-topic
```

在各自分支调试，提交中注明修改原因、对应测试及未验收项。上传保留已有提交，不使用force覆盖远端历史；推送后核对远端main与本地HEAD的完整哈希。公开仓库可以被克隆；直接推送权限仍由仓库所有者管理。

11-02 的 IOC 集成失败与 PC 零状态帧保留在[通信问题复盘](通信问题复盘_20261102.md)。后续 IOC 修复、VCP 双向回帧和大场地横移记录见[测试索引](tests/README.md)。

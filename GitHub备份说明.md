# gongchuang-robot-stm32 备份说明

项目名称：工创赛STM32机器人固件。当前用户指定的GitHub仓库为 `https://github.com/whw2861425-hash/-`；用户选择暂时保留实际仓库名 `-`。

备份要求为Private。2026-11-02独立检查GitHub API时该仓库仍返回Public；在可见性确认为Private前，不上传代码。本地提交和离线bundle可独立恢复，不代表GitHub已经收到备份。最终执行状态见本地 `backups/backup_status.json`。

## 本地备份

- 代码、工程、驱动、测试输入、原始历史数据、报告与归档纳入Git。
- 可重建的Keil对象、主机测试EXE、Python缓存及本地工作流状态不纳入。
- 当前匹配HEX/AXF/MAP及构建日志保存在 `tests/communication_review_20261102/firmware_3c6d6419.zip`，避免仅保存HEX而丢失调试符号。
- `backups/gongchuang-robot-stm32-20261102.bundle` 为离线Git备份，不纳入自身提交。用 `git bundle verify` 验证；需要恢复时执行 `git clone <bundle完整路径> <新目录>`。

## 继续上传

先用GitHub读取接口确认该仓库的 `private=true` / `visibility=private`。只有确认私有、目标仓库身份及远端分支状态后，才向其推送；不使用force覆盖已有远端历史。推送后比较远端main与本地HEAD的完整哈希，并将结果写入本地备份状态。

本轮固件保持原样，未重新编译、烧录或连接硬件。通信分项通过、IOC集成失败和端到端回帧未验收均已在[通信问题复盘](通信问题复盘_20261102.md)及[验证摘要](tests/communication_review_20261102/validation_summary.json)中明确。

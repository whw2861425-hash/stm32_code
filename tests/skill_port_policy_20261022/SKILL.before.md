---
name: stm32-autodebug
description: 在 Windows 上为现有 Keil MDK STM32/Cortex-M 工程编译、烧录并实机验收固件，或把编译失败、HardFault、死机和串口超时定位到源码。用于用户要求上板验证或闭环调试时；不适用于非 Keil 工具链。
---

# STM32 AutoDebug

使用随技能安装的工具链完成 STM32 固件闭环。用户的明确要求优先于本技能；解释、审阅或只生成代码的请求不授权烧录硬件。

## 入口与资料

令 `SKILL_DIR` 为本 `SKILL.md` 所在目录，`KIT_DIR` 为其下的 `kit/`，`PYTHON` 为其下的 `.venv/Scripts/python.exe`。保持这些目录完整。

- 开始任务时只检查目标工程和完成任务所需的文件。
- 执行闭环、解释退出码或处理失败时，读取 `kit/AGENTS.md` 的相关章节。
- 环境安装、支持范围和排错：按需读取 `kit/README.md`。
- 配置、时序或 MCP 细节：仅在相关任务中读取 `kit/docs/ADVANCED.md`。

目标工程里若已有注入版 `run_autodebug.py` 和 `AGENTS.md`，优先使用工程内版本；否则从 `KIT_DIR` 调用。

## 工作方式

1. 找到现有 `.uvprojx`，确认用户要求的是分析、只编译，还是包含烧录和实机验收的完整闭环。
2. 仅当缺少的晶振、引脚、电平、外设地址或串口信息会影响正确性或硬件安全时，提出一个聚焦问题；其余信息从工程和已连接设备中检测。
3. 修改源码或工程后，使用工具链提供的命令注册源文件、包含路径、宏、HAL 模块或崩溃追踪器，不手写 `.uvprojx`。
4. 按用户授权的范围运行：
   - 只编译：`"<PYTHON>" "<KIT_DIR>/run_autodebug.py" --project "<project>.uvprojx" --no-flash`
   - 完整闭环：`"<PYTHON>" "<KIT_DIR>/run_autodebug.py" --project "<project>.uvprojx"`
5. 以进程退出码和 `diagnostic_report.json` 为证据。代码原因的失败可在原任务范围内修复并重跑；探针、供电、接线或串口链路失败应报告具体检查项，不通过猜测改源码。
6. 完整闭环仅在退出码为 `0` 时完成。若用户只授权编译，则以新生成产物和零编译错误作为完成证据。退出码 `5`（`STALLED`）时停止自动修改并说明重复失败。

## 不可省略的约束

- 完整闭环必须由工具链维持“烧录后保持 halt → 打开串口 → resume”的顺序，避免丢失启动输出。
- HAL/CubeMX 工程的用户代码放在 `USER CODE BEGIN/END` 区块内。
- 新建 `.c` 文件必须注册进 Keil 工程；启用新 HAL 外设优先使用 `--enable-hal`。
- 固件需要在成功路径打印支持的通过令牌；需要源码级 HardFault 归因时安装并初始化追踪器。具体契约见 `kit/AGENTS.md` §3。
- 高功率负载、未知电压或可能损坏硬件的操作，先取得必要参数并保留软件限幅。

## 结果说明

报告本轮实际执行范围、退出码、诊断报告路径和可验证结论。区分已测量结果、仅编译结果和因缺少硬件/串口而未验证的部分。

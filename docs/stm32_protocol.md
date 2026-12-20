# 树莓派 ↔ STM32H743 串口通信协议说明

```text
协议版本：v4.0
适用工程：my_project / 智能救援小车
树莓派端实现：src/rescue_control/rescue_control/protocol.py
更新日期：2026-12-06（按当前 STM32H743 固件实际实现同步）
```

本文档是树莓派与 STM32H743 的**字节级接口约定**。STM32 端按本文实现后，
可直接与 `rescue_control/serial_bridge.py` 互通。

v4.0 变化：

- 上行帧由 21B 扩展到 **27B**（完整 33B）：新增 `stamp_ms`（u32）和 `servo_cdeg`（i16，后置 S288 相对复位点 150° 的有符号角，`-15000~+15000`，0.01°）；
- 上行仍保留里程计、三个速度、电压；`x_mm` 前正、`y_mm` 左正、`yaw_cdeg`/`omega_mrad_s` 均为逆时针（CCW）为正；
- 新增电脑→树莓派 UDP 类型 `0x30`（区域观测，36B payload），用于后置摄像头定位；
- 下行 `0x10` 扩展到 **12B**（完整 18B，`gimbal_deg` 为 `int16` 0~300，150 为复位基准）；后置 S288 由 H743 通过 `UART5 (PB13)` 6 Mbps 单线半双工控制。

---

## 1. 物理层

| 项目 | 约定 |
|---|---|
| 接口 | UART TTL，3.3V |
| 波特率 | **921600** |
| 数据位 | 8 |
| 校验位 | None |
| 停止位 | 1 |
| 流控 | 无 |
| 树莓派端口 | `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`（CH340） |
| 建议固定路径 | `/dev/serial/by-id/...` |
| 公共地 | 必须共地 |


串口采用**二进制帧**，所有多字节整数均为**小端序（little-endian）**。

---

## 2. 帧格式

```text
+--------+--------+--------+--------+------------------+--------+--------+
| 0xAA   | 0x55   | type   | len    | payload          | CRC_L  | CRC_H  |
+--------+--------+--------+--------+------------------+--------+--------+
  包头 2B          1B       1B       len 字节            2B（小端）
```

| 字段 | 长度 | 说明 |
|---|---:|---|
| Header | 2 | 固定 `0xAA 0x55` |
| type | 1 | 帧类型 |
| len | 1 | payload 长度，0~64 |
| payload | len | 业务数据 |
| CRC16 | 2 | Modbus CRC16，小端，低字节先发 |

### 2.1 CRC16

- 算法：Modbus CRC16
- 多项式：`0xA001`（反射）
- 初值：`0xFFFF`
- 计算范围：**type + len + payload**，不包含 `AA 55`
- 结果按小端写入：先 `CRC & 0xFF`，再 `CRC >> 8`

```c
uint16_t proto_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x0001)
                crc = (crc >> 1) ^ 0xA001;
            else
                crc >>= 1;
        }
    }
    return crc;
}
```

### 2.2 帧类型

| type | 方向 | 名称 | payload 长度 |
|---:|---|---|---:|
| `0x10` | 树莓派 → H743 | MotionCommand | 12 |
| `0x11` | H743 → 树莓派 | H743State v4 | 27 |
| `0x30` | 电脑 → 树莓派（UDP） | LocalizationObservation | 36 |

未识别的 type 必须忽略，不得导致解析器崩溃。

---

## 3. 下行帧：树莓派 → H743（0x10）

### 3.1 结构体

```c
#pragma pack(push, 1)
typedef struct {
    uint8_t seq;              // 0~255 循环递增
    uint8_t mode;             // 0=STOP 1=NAV 2=ALIGN 3=PUSH
    int16_t v_y_mm_s;         // 前后速度，mm/s（前进为正）
    int16_t v_x_mm_s;         // 横移速度，mm/s（右移为正）
    int16_t omega_mrad_s;     // 角速度，mrad/s（逆时针为正）
    uint8_t servo;            // 0=HOLD 1=UP 2=DOWN
    uint8_t mech;             // 0=HOLD 1=CLOSE 2=OPEN
    int16_t gimbal_deg;       // 舵机目标角 0~300；150=复位基准（相对复位 -150°~+150°）
} proto_motion_t;
#pragma pack(pop)
```

- 长度固定 **12 字节**
- 完整帧长度：`2 + 1 + 1 + 12 + 2 = 18 字节`
- 速度限制：`-30000 ~ +30000`
- `gimbal_deg` 是有符号 `int16` 舵机目标角，合法范围 `0~300`（负数或 `>300` 将整帧拒绝）。
  STM32 将当前手调标定复位角（`S288_HOME_RAD`）映射为 `gimbal_deg = 150`（逻辑 `0°`）：
  `0 / 150 / 300` 分别对应相对复位角的 `-150° / 0° / +150°`（PB11 同步线性映射到 `500 / 1500 / 2500 μs`）。
  串口层对外的车体系云台角为 **-240~+60** 时，由 `serial_bridge` 通过 `raw = 60 - body` 转成原始值；初始 raw `150`（车体 `-90°`）。

### 3.2 mode

| 值 | 名称 | 含义 |
|---:|---|---|
| 0 | STOP | 停车，速度强制为 0 |
| 1 | NAV | 导航行驶 |
| 2 | ALIGN | 对准目标 |
| 3 | PUSH | 推进/抓取阶段 |

### 3.3 servo（垂直云台）

| 值 | 名称 |
|---:|---|
| 0 | HOLD |
| 1 | UP |
| 2 | DOWN |

### 3.4 mech（爪子）

| 值 | 名称 |
|---:|---|
| 0 | HOLD |
| 1 | CLOSE |
| 2 | OPEN |

### 3.5 gimbal_deg（水平云台 / 后置 S288）

- 单位：度（`int16` 小端）
- 范围：`0~300`（`150` = 复位基准 / 车体 `-90°`，`0` = 相对复位 `-150°`，`300` = 相对复位 `+150°`）
- 上电/初始化：`150`（STM32 上电/复位后自动回位至标定复位点 `150°` 并保持）
- 树莓派 `serial_bridge` 订阅 `/servo/angle`（`std_msgs/Int16`），
  每帧下发当前角度；无新角度时保持 `150`/最后值。
- 后置宇树 S288 由 H743 通过 `UART5 (PB13)` 6 Mbps 单线半双工驱动，同时 `PB11 / TIM2_CH4` 输出 `0~300° → 500~2500 μs` 线性 PWM，树莓派不再占用 GPIO18。

### 3.6 发送频率

- 默认 **50Hz**（`send_rate=50.0`）
- 即使停车也持续发送 STOP 帧，作为 H743 的心跳
- `seq` 每帧加 1，溢出后回到 0

---

## 4. 上行帧：H743 → 树莓派（0x11）

### 4.1 结构体（v4）

```c
#pragma pack(push, 1)
typedef struct {
    uint8_t  seq;             // 0~255 循环递增
    int32_t  x_mm;            // 里程计 x（车头前方为正），mm
    int32_t  y_mm;            // 里程计 y（车体左方为正），mm
    int32_t  yaw_cdeg;        // 航向，0.01 度（逆时针为正）
    int16_t  v_y_mm_s;        // 前后速度，mm/s（前进为正）
    int16_t  v_x_mm_s;        // 横移速度（右移为正），mm/s
    int16_t  omega_mrad_s;    // 当前角速度，mrad/s（逆时针为正）
    uint16_t voltage_mv;      // 电池电压，mV
    uint32_t stamp_ms;        // H743 采样毫秒时间戳
    int16_t  servo_cdeg;      // 后置舵机相对复位点(150°)的有符号角，0.01 度（-15000~+15000，复位点=0）；0x7FFF=未知
} proto_state_t;
#pragma pack(pop)
```

- 长度固定 **27 字节**
- 完整帧长度：`2 + 1 + 1 + 27 + 2 = 33 字节`
- 必须 1 字节对齐
- `stamp_ms` 为 H743 上电后的毫秒 tick（`HAL_GetTick()`）；树莓派用到达时刻做历史对齐。
- `servo_cdeg` 为 H743 后置 S288 相对复位点（`gimbal_deg = 150`）的**有符号偏角**（`-15000~+15000`，单位 0.01°；复位点 `150°` 回传 `0`，`0°` 回传 `-15000`，`300°` 回传 `+15000`）；建立基准前、反馈超时（>200 ms）或离线时填 `0x7FFF`。
  树莓派 `serial_bridge` 如需还原 `0~300°` 原始角，可按 `raw_deg = 150.0 + servo_cdeg / 100.0` 换算，再按 `body = 60 - raw_deg`（等价于 `body = -90.0 - servo_cdeg / 100.0`）得到车体角。

### 4.2 字段单位

| 字段 | 单位 | 说明 |
|---|---|---|
| `x_mm` | mm | 里程计 x，车头前方为正 |
| `y_mm` | mm | 里程计 y，车体左方为正 |
| `yaw_cdeg` | 0.01° | 航向，**逆时针（CCW）为正**；例：`-4500` = 顺时针 45.00° |
| `v_y_mm_s` | mm/s | 前后速度，前进为正 |
| `v_x_mm_s` | mm/s | 横移速度，右移为正 |
| `omega_mrad_s` | mrad/s | 当前角速度，**逆时针（CCW）为正** |
| `voltage_mv` | mV | 电池电压，例：`12000` = 12.000V |
| `stamp_ms` | ms | H743 采样时间（`HAL_GetTick()`）；融合用到达时刻 + 该值做调试 |
| `servo_cdeg` | 0.01° | 后置舵机相对复位点(150°)的有符号角（`-15000~+15000`，复位点 `0`）；`0x7FFF` 表示未知 |

### 4.3 发送频率

- 建议 **50Hz**（与下行同频或更高）
- 树莓派超过 3 秒收不到状态帧会打印告警
- H743 上电后主动持续发送，不必等待树莓派先发

---

## 4A. 电脑 → 树莓派 UDP 定位观测（0x30）

电脑把后置摄像头看到的**区域中心**按每个区域一包发给树莓派，树莓派用
`localization_fusion` 与 H743 速度预测融合。该包**不是**运动控制包，不能与
0x20 混用。

### 4A.1 帧与结构

```text
AA 55 30 24 | payload 36B | CRC_L CRC_H
```

```c
#pragma pack(push, 1)
typedef struct {
    uint8_t  seq;             // 包序号 0~255
    uint64_t stamp_us;        // 拍摄时刻，ROS epoch 微秒
    uint8_t  obs_index;       // 同一帧内第几个区域，0 起
    uint8_t  obs_count;       // 同一帧内区域总数
    uint8_t  kind;            // 0=未知 1=出发区 2=安全区(红/蓝未知) 3=红 4=蓝
    uint8_t  flags;           // bit0=yaw_valid, bit1=cov_valid
    int16_t  x_mm;            // 区域中心相对后置摄像头：x 沿光轴向前
    int16_t  y_mm;            // 区域中心相对后置摄像头：y 向左
    int16_t  yaw_cdeg;        // 区域一条边相对摄像头前向，0.01°，左正
    float    cov_xx;          // x 方差，m²
    float    cov_xy;          // xy 协方差，m²
    float    cov_yy;          // y 方差，m²
    float    cov_yaw;         // yaw 方差，rad²
    uint8_t  confidence;      // 0~100
} proto_localization_t;
#pragma pack(pop)
```

- payload 固定 **36B**；UDP 包总长 **42B**；
- 所有值小端；
- 电脑**不要**做车体/map 变换；树莓派按拍摄时舵机角做 `T_base_cam(α)`；
- 摄像头平面约定：**x 沿光轴向前，y 向左**；
- `stamp_us` 必须是拍摄时刻，不是发送时刻；多个区域用相同 `stamp_us`，
  用 `obs_index/obs_count` 表示；
- 图像由树莓派采集时，电脑必须使用随帧 HTTP 头
  `X-Capture-Time-Us`（见 `docs/camera_frame_timestamp.md`），
  不能使用电脑本地时间；
- 安全区数量/身份不确定时：`kind=2`，由树莓派按当前位姿最近邻关联；
  已知红/蓝时用 3/4；
- 电脑给出的协方差原样带入 EKF；没有协方差时 `flags` 不置 bit1。

### 4A.2 边线朝向的语义与符号

`yaw_cdeg` 是**区域的一条边**相对摄像头前向的水平角，不是区域法向、也不是车体 yaw：

- **左转为正、右转为负**；
- 出发区是正方形，边方向按 **90° 周期**折到 `(-45°, +45°]`；
- 安全区是长方形，长边方向按 **180° 周期**折到 `(-90°, +90°]`；
- 只有 `flags.bit0=1`（`yaw_valid`）时才可信；为 0 时数值仍在，但不要用于融合。

场轴先验（区域边线与场地轴平行）下，Pi 用下式反推车体 yaw：

```text
θ_bc = rear_cam_yaw_at_ref_deg + servo_yaw_sign * (servo_deg - servo_ref_deg)
raw  = -yaw_cdeg - θ_bc
measured = yaw_pred + wrap_period(raw - yaw_pred, period)
```

其中 `period=90°`（出发区）或 `180°`（安全区）。`wrap_period` 把差值折到
`(-period/2, period/2]`，保证正方形四边等价、长方形无正反。

**方向注意**：摄像头朝后时 `θ_bc=-90°`；若实测方向相反，先检查
`rear_cam_yaw_at_ref_deg` 和 `servo_yaw_sign`，不要直接改 `yaw_cdeg` 符号。
0x30 的 `yaw_cdeg` 只描述边线，Pi 侧负责把它变成车体航向。

---

## 5. 安全与看门狗

### 5.1 H743 端必须实现

```text
200ms 内没有收到合法 0x10 帧
    -> 立即停车：v_y=0, v_x=0, omega=0
    -> 关闭四轮电机输出（进入安全状态）
    -> 后置 S288 在自身反馈正常时保持最后有效角度。反馈超过 200 ms 未更新、连续 5 帧超过 82℃ 或硬件 MError 时发送 mode 0。故障恢复要求无硬件错误、温度 ≤75℃ 且连续健康 500 ms，漏帧重新计时。重新使能从实测位置起步。
    -> PB11 第三路 PWM 保持最后脉宽；重新上电/复位默认回位至 raw 150°（servo_cdeg=0，车体 -90°）
```

该逻辑必须独立于树莓派，不能只依赖树莓派的 STOP 指令。

### 5.2 树莓派端行为

- 超过 `watchdog_timeout=0.5s` 没有新的 `/h743/motion_cmd`：
  - 自动下发 `mode=STOP, v_y=0, v_x=0, omega=0`
  - 保留当前 servo/mech；`gimbal_deg` 保留最后角度
- 串口打开失败：每 2 秒重试
- 3 秒没有状态帧：打印告警
- 程序退出：发送 STOP 帧后关闭串口

### 5.3 推荐安全顺序

```text
上电
  -> H743 进入 STOP，电机不使能，水平云台回到车体系 -90°（原始 150°，servo_cdeg=0）
  -> 树莓派打开串口，开始发 STOP 帧（车体系 -90° → 原始 gimbal_deg=150）
  -> 收到第一帧合法状态后，状态机才允许 NAV
  -> 任何通信中断/连续校验失败 -> STOP
```

---

## 6. 解析与容错

树莓派端 `FrameParser`：

1. 搜索 `AA 55`；
2. 读取 `len`，`len > 64` 时丢弃包头重新同步；
3. 收满 `2 + 2 + len + 2` 字节后校验 CRC；
4. CRC 错误：只丢弃 1 字节，继续搜索；
5. CRC 正确：返回 `(type, payload)`，删除整帧；
6. 未知 type：忽略，不崩溃。

STM32 端接收下行帧也采用同样的重同步策略。

---

## 7. 坐标与单位约定

- 树莓派发布：
  - `/odom`：H743 原始里程计（odom 坐标系）
  - `/h743/state`：电压 + 三个速度（**无爪状态/无 mode**）
  - `/localization/pose`：加初始位姿变换后的 map 位姿
- 初始变换：

```text
p_map = R(yaw0) * p_odom + [initial_x, initial_y]
yaw_map = yaw_odom + yaw0
```

- 当前默认出发点：`(0.15, 2.85, -90°)`
- 角度换算：`yaw_cdeg / 100.0` 得度，再乘 `π/180` 得弧度

---

## 4B. 电脑 → 树莓派 UDP 云台追踪（0x31）

电脑用第二路画面闭环算出水平舵机目标角，通过 UDP 6004 发给 Pi；`enable=1`
时电脑独占水平舵机，网页/手柄/0x20 的 gimbal 字节不覆盖它。

```text
AA 55 31 04 | seq | angle(i16) | enable | CRC16
共 10B，angle=0~300（150=车体 -90），enable=1 追踪/0 松开
```

- Pi 收到 `enable=1` 后把角度转成车体角并下发 H743；最近 300ms 内持续有效。
- 角度越界回执 `0x32` result=1；正常 result=0；未接管 result=2。
- 收到 `enable=0` 停止追踪、保持当前角度；0x20/手柄恢复控制。
- Pi 侧按 `body = 60 - raw` 转车体角；`150°` 对应车体 `-90°`，正常。
- 参数：`gimbal_udp_port=6004`、`gimbal_tracking_timeout=0.3`、
  `gimbal_raw_min=0`、`gimbal_raw_max=300`（`control_params.yaml`）。

## 8. 标准测试向量

### 8.1 下行测试帧（12 B 载荷 / 18 B 完整帧）

字段：

```text
seq=1, mode=NAV(1), v_y=100mm/s, v_x=-20mm/s,
omega=-50mrad/s, servo=UP(1), mech=OPEN(2), gimbal_deg=150°
```

完整 18 字节：

```text
AA 55 10 0C 01 01 64 00 EC FF CE FF 01 02 96 00 DA FD
```

分解：

```text
AA 55          帧头
10             类型 MotionCommand
0C             payload 长度 12
01             seq
01             mode=NAV
64 00          v_y=100 mm/s
EC FF          v_x=-20 mm/s
CE FF          omega=-50 mrad/s（逆时针为正）
01             servo=UP
02             mech=OPEN
96 00          gimbal_deg=150°（int16 小端，复位基准）
DA FD          CRC16=0xFDDA，小端
```

### 8.2 上行测试帧（v4，27 B 载荷 / 33 B 完整帧）

字段：

```text
seq=2, x=150mm, y=2850mm, yaw=-4500(=-45.00°, 顺时针 45°),
v_y=100mm/s, v_x=-20mm/s, omega=-50mrad/s,
voltage=12000mV, stamp_ms=123456, servo_cdeg=900(+9.00°, 相对复位点 150°)
```

payload（27 字节）：

```text
02 96 00 00 00 22 0B 00 00 6C EE FF FF
64 00 EC FF CE FF E0 2E 40 E2 01 00 84 03
```

完整 33 字节：

```text
AA 55 11 1B 02 96 00 00 00 22 0B 00 00 6C EE FF FF
64 00 EC FF CE FF E0 2E 40 E2 01 00 84 03 47 74
```

分解：

```text
AA 55          帧头
11             类型 H743State
1B             payload 长度 27
02             seq
96 00 00 00    x=150 mm
22 0B 00 00    y=2850 mm
6C EE FF FF    yaw=-4500 = -45.00°（逆时针为正）
64 00          v_y=100 mm/s
EC FF          v_x=-20 mm/s
CE FF          omega=-50 mrad/s（逆时针为正）
E0 2E          voltage=12000 mV
40 E2 01 00    stamp_ms=123456 ms
84 03          servo_cdeg=900 = +9.00°（相对复位点 150°）
47 74          CRC16=0x7447，小端
```

---

## 9. STM32 端参考头文件

可直接使用的头文件：[`stm32_protocol.h`](stm32_protocol.h)。

```c
#pragma pack(push, 1)
typedef struct {
    uint8_t seq;
    uint8_t mode;
    int16_t v_y_mm_s;
    int16_t v_x_mm_s;
    int16_t omega_mrad_s;
    uint8_t servo;
    uint8_t mech;
    int16_t gimbal_deg;       // 0~300，150 为复位基准
} proto_motion_t;

typedef struct {
    uint8_t  seq;
    int32_t  x_mm;
    int32_t  y_mm;
    int32_t  yaw_cdeg;        // 0.01°，逆时针为正
    int16_t  v_y_mm_s;
    int16_t  v_x_mm_s;
    int16_t  omega_mrad_s;    // mrad/s，逆时针为正
    uint16_t voltage_mv;
    uint32_t stamp_ms;
    int16_t  servo_cdeg;      // 0.01°，相对复位点 150°（-15000~+15000），0x7FFF=未知
} proto_state_t;
#pragma pack(pop)

_Static_assert(sizeof(proto_motion_t) == 12, "motion payload must be 12 bytes");
_Static_assert(sizeof(proto_state_t) == 27, "state payload must be 27 bytes");
```

---

## 10. 联调检查表

- [ ] 波特率 921600、8N1、共地
- [ ] H743 能收到 `AA 55 10 0C ...` 下行帧（18 B）
- [ ] H743 解析 `seq/mode/v_y/v_x/omega/servo/mech/gimbal_deg(i16)` 正确
- [ ] H743 在 `gimbal_deg=0/150/300` 时 S288 分别转动到 `-150°/0°/+150°`（`PB11` 对应 `500/1500/2500 μs`）
- [ ] 树莓派能收到 `AA 55 11 1B ...` 上行帧（33 B）
- [ ] `x_mm/y_mm/yaw_cdeg/omega_mrad_s/servo_cdeg` 符号和单位正确（`yaw`/`omega` 逆时针为正，`servo_cdeg` 复位点为 `0`）
- [ ] 电压单位正确
- [ ] 上行不再有 mode/爪子 flags/云台角度
- [ ] 拔掉串口 200ms 内 H743 自动停车
- [ ] 树莓派停止发送 500ms 后自动发 STOP
- [ ] CRC 错误不会导致程序卡死
- [ ] 连续运行 10 分钟无丢帧/错位

---

## 11. 与 ROS 2 话题的对应

| 方向 | ROS 话题 | 消息类型 |
|---|---|---|
| 订阅 | `/h743/motion_cmd` | `rescue_msgs/MotionCommand` |
| 订阅 | `/servo/angle` | `std_msgs/Int16`（车体系 -240~+60；含 -90） |
| 发布 | `/odom` | `nav_msgs/Odometry` |
| 发布 | `/h743/state` | `rescue_msgs/H743State` |
| 发布 | `/localization/pose` | `geometry_msgs/PoseStamped` |

树莓派端：

- `src/rescue_control/rescue_control/protocol.py`
- `src/rescue_control/rescue_control/serial_bridge.py`
- `src/rescue_bringup/config/control_params.yaml`

STM32 端实现本文第 3、4、5 节即可。


## 坐标变换（串口段执行，协议不变）

H743 原始字段为 `x_mm`（车头前正）、`y_mm`（车体左正）、`yaw_cdeg`（**逆时针 CCW 为正**）、`omega_mrad_s`（**逆时针 CCW 为正**）。若 `serial_bridge` 转为 `base_link`（x 右、y 前、yaw 逆时针为正），对应平面旋转 `-90°`（无镜像反射）：

```text
x_base   = -y_mcu
y_base   =  x_mcu
yaw_base =  yaw_mcu
```

即：MCU 与 `base_link` 同为右手系（逆时针为正），**`yaw` 和角速度 `omega_mrad_s` 均不取反**；
`/odom`、`/localization/pose`、`/h743/state.odom` 使用变换后的 base 值；
`v_y` 仍表示前进速度，`v_x` 表示右移速度。
`initial_x/y/yaw_deg` 作用在变换后的 base 上；`initial_yaw_deg` 仍需按现场朝向标定。

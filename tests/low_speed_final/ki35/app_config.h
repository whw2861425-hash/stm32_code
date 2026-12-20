#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* 工程唯一的应用调参入口（无 HAL/RTOS 依赖，可用于主机测试）。
 * 修改后重新编译、下载才生效；调试器运行时 mailbox 仍可临时覆盖电机配置。
 * 当前算法为增量式 PI，无 D 项；不要添加一个未接入算法的 Kd 宏。
 * 保留原值与运算精度；硬件映射、协议字节值及数学常数不作为调参项。
 */

/* 1. 电机闭环：RPM、m/s、PWM 千分比；Ki 按参考 10ms 离散周期填写 */
#define MOTOR_COUNT 4U
#ifndef MOTOR_PERIOD_MS
#define MOTOR_PERIOD_MS 1U
#endif
#define MOTOR_SPEED_WINDOW ((MOTOR_PERIOD_MS < MOTOR_SPEED_WINDOW_MS) ? (MOTOR_SPEED_WINDOW_MS / MOTOR_PERIOD_MS) : 1U)
#define MOTOR_REFERENCE_PERIOD_S 0.010f
#define MOTOR_PERIOD_S ((float)MOTOR_PERIOD_MS * 0.001f)
#define MOTOR_COUNTS_PER_REV 22569.0f
#define MOTOR_WHEEL_DIAMETER_M 0.065f /* User-confirmed actual wheel diameter. */
#define MOTOR_WHEEL_PERIMETER_M (3.14159265f * MOTOR_WHEEL_DIAMETER_M)
#define MOTOR_MPS_PER_RPM (MOTOR_WHEEL_PERIMETER_M / 60.0f)
#define MOTOR_REFERENCE_PWM_PERIOD 16800.0f /* 原厂 PI 的参考单位，非 TIM5 ARR */
#define MOTOR_DEFAULT_KP 700.0f /* P：参考 PWM counts/(m/s)，不是 RPM 单位 */
#define MOTOR_DEFAULT_KI 370.0f /* I：每 10ms 的离散增益；1ms 时自动换算为 37 */
/* 低速负载下缩短起步欠速。按目标轮速绝对值调度，30～60 RPM 线性退回基础 Ki。 */
#ifndef MOTOR_LOW_SPEED_KI_MULTIPLIER
#define MOTOR_LOW_SPEED_KI_MULTIPLIER 2.0f
#endif
#define MOTOR_LOW_SPEED_KI_FULL_RPM 30.0f
#define MOTOR_LOW_SPEED_KI_END_RPM 60.0f
/* Low-speed launch only. Fade out both additions by 15 RPM. */
#ifndef MOTOR_CREEP_KI_MULTIPLIER
#define MOTOR_CREEP_KI_MULTIPLIER 3.5f
#endif
#ifndef MOTOR_LAUNCH_PERMILLE
#define MOTOR_LAUNCH_PERMILLE 25U
#endif
#define MOTOR_LAUNCH_RAMP_RPM 3.0f
#define MOTOR_CREEP_FULL_RPM 6.0f
#define MOTOR_CREEP_END_RPM 15.0f
#if MOTOR_LAUNCH_PERMILLE > 50U
#error "Launch preload exceeds 50 permille"
#endif
#define MOTOR_DEFAULT_SLEW_RPM_S 780.0f /* 目标斜坡 RPM/s，控制器不固定限速 */
#define MOTOR_DEFAULT_OUTPUT_LIMIT 1000 /* Full PWM range, permille; user requested. */
#define MOTOR_TIMEOUT_MS 500U
#define MOTOR_GRACE_MS 300U
#define MOTOR_NO_FEEDBACK_MS 500U

/* 夹爪方向为前。A左前、B左后、C右后、D右前。
 * 2026-12-16 架空实测原输出均朝后且计数为负，仅翻转驱动极性。 */
#define MOTOR_ENCODER_SIGN_A (-1)
#define MOTOR_ENCODER_SIGN_B (-1)
#define MOTOR_ENCODER_SIGN_C 1
#define MOTOR_ENCODER_SIGN_D 1
#define MOTOR_OUTPUT_SIGN_A 1
#define MOTOR_OUTPUT_SIGN_B (-1)
#define MOTOR_OUTPUT_SIGN_C (-1)
#define MOTOR_OUTPUT_SIGN_D 1
#define MOTOR_DISPLAY_FILTER_RETAIN 0.75f /* 参考周期保留系数，实际按 dt 换算 */
#define MOTOR_SPEED_WINDOW_MS 5U
#define MOTOR_PWM_FULL_SCALE 1000 /* 千分比单位，不是速度上限 */
#define MOTOR_NO_FEEDBACK_DUTY 200 /* 达到 20% 输出后检查编码器 */
#define MOTOR_CONFIG_KP_MAX 1000.0f
#define MOTOR_CONFIG_KI_MAX 10000.0f
#define MOTOR_CONFIG_SLEW_MAX_RPM_S 3900.0f

/* 2. 里程计几何：轴距/轮距单位 m，轮径与编码器换算共用上节配置 */
#define CHASSIS_WHEELBASE_M 0.140f
/* Wheel center spacing: 160.4 mm between inner faces plus 30.4 mm wheel width. */
#define CHASSIS_TRACK_WIDTH_M 0.1908f
#define CHASSIS_YAW_LEVER_M ((CHASSIS_WHEELBASE_M + CHASSIS_TRACK_WIDTH_M) * 0.5f)

/* 里程计与静止判定；小角阈值用于 SE(2) 泰勒展开。 */
#define ODOM_SMALL_ANGLE_RAD 1e-5
#define ODOM_RESET_MAX_RPM 0.5f
#define ODOM_STALE_MS 100U
/* 3. 舵机：夹爪 PB14 / 云台 PB10，脉宽单位 us */
/* 舵机调试参数统一入口。单位均为微秒(us)，不是角度。
 * 修改下面配置值后，重新编译并下载固件才会生效。
 * 各个状态各自使用下面的配置值；相同脉宽对应相同指令位置。
 * 0表示停脉冲，不用于开/闭或俯/仰位置配置。 */

/* PB14 PTK7462：手调使用通用 PWM 范围，机械行程待标定。 */
#define GRIPPER_MIN_US        SERVO_MIN_PULSE_US
#define GRIPPER_CENTER_US     1500U
#define GRIPPER_MAX_US        SERVO_MAX_PULSE_US
#ifndef GRIPPER_OPEN_US
#define GRIPPER_OPEN_US       740U
#endif
#ifndef GRIPPER_CLOSE_US
#define GRIPPER_CLOSE_US      1450U
#endif

/* PB10 云台：仰 / 俯。 */
#ifndef GIMBAL_UP_US  
#define GIMBAL_UP_US          1300U
#endif
#ifndef GIMBAL_DOWN_US
#define GIMBAL_DOWN_US        1700U
#endif

/* PB11 旋臂（众灵科技 PM25S）：安装后按机构行程标定。 */
#ifndef ARM_UP_US
#define ARM_UP_US             1500U
#endif
#ifndef ARM_DOWN_US
#define ARM_DOWN_US           575U
#endif

/* 三路 PWM 舵机上电及重新初始化位置。可选已有动作宏，或直接填脉宽（如 1500U）。 */
#ifndef GRIPPER_BOOT_US
#define GRIPPER_BOOT_US       GRIPPER_OPEN_US
#endif
#ifndef GIMBAL_BOOT_US
#define GIMBAL_BOOT_US        GIMBAL_UP_US
#endif
#ifndef ARM_BOOT_US
#define ARM_BOOT_US           ARM_DOWN_US       
#endif

/* 树莓派协议 servo=云台(PB10)，mech=夹爪(PB14)；0可关闭机构映射。 */
#ifndef RPI_ACTUATORS_ENABLE
#define RPI_ACTUATORS_ENABLE  1
#endif

/* v3/v4 gimbal_deg 仅驱动后置 S288：0..300° 线性映射（150° 为复位中位）。
 * 0可关闭，恢复“只校验不驱动”的旧行为。 */
#ifndef RPI_GIMBAL_DEG_ENABLE
#define RPI_GIMBAL_DEG_ENABLE 1
#endif

/* 3b. 后置宇树 S288 单总线舵机（UART5 PB13，AF14 单线半双工，6 Mbps）。
 * S288_ENABLE=1 时通过 PLL2Q=96 MHz 驱动 USART234578（UART5 6 Mbps 零误差，
 * USART2 调试与 USART3 IMU 在 115200 下误差仅 0.04%，并同步重算 BRR）。 */
#ifndef S288_ENABLE
#define S288_ENABLE 1
#endif
#if S288_ENABLE != 0 && S288_ENABLE != 1
#error "S288_ENABLE must be 0 or 1"
#endif
#define S288_ID 0U
#define S288_KP 8.0f
#define S288_KI 12.0f                    /* 外环力矩积分增益 [N*m/(rad*s)]（方案A） */
#define S288_KD 0.25f
#define S288_I_TOR_MAX 0.08f             /* 抗积分饱和力矩限幅 [N*m]（远低于 0.2 N*m 堵转） */
#define S288_I_BAND_RAD 0.05235988f      /* 积分分离门限：3.0 deg */
#define S288_I_DEADBAND_RAD 0.0005236f   /* 静态保持死区：0.03 deg，抑制微抖 */
#define S288_LIM_KP 10.0f
#define S288_LIM_KD 2.0f
#define S288_LIM_TOR 0.2f
#define S288_LIM_SPD 10.0f
#define S288_MAX_RATE_RAD_S 1.5f
#define S288_MAX_ACCEL_RAD_S2 6.0f
#define S288_MAX_TEMP_C 82               /* 官方驱动板保护 90℃，留 8℃ 余量（原 70℃ 易在常规保持时误锁存） */
#define S288_RECOVER_TEMP_C 75           /* 过温滞回恢复门限，防止边界抖动 */
#define S288_FAULT_RECOVER_MS 500U       /* 故障消除且温度回落后的连续健康确认时间 */
#define S288_STALE_MS 200U
#define S288_HOME_CMD_DEG 150            /* 树莓派编码 150 对应 S288 复位角（逻辑 0°） */
#ifndef S288_ABS_HOME_ENABLE
#define S288_ABS_HOME_ENABLE 1           /* 1: 使用固定标定位置；0: 使用本次启动位置 */
#endif
#if S288_ABS_HOME_ENABLE != 0 && S288_ABS_HOME_ENABLE != 1
#error "S288_ABS_HOME_ENABLE must be 0 or 1"
#endif
#ifndef S288_HOME_RAD
#define S288_HOME_RAD 1.996314406f       /* 2026-12-03 手调校正后实测值 [rad]，约 114.380° */
#endif
#ifndef S288_BOOT_AUTO_HOME
#define S288_BOOT_AUTO_HOME 1            /* 1: 启动时先到标定位置；0: 等待树莓派指令 */
#endif
#if S288_BOOT_AUTO_HOME != 0 && S288_BOOT_AUTO_HOME != 1
#error "S288_BOOT_AUTO_HOME must be 0 or 1"
#endif
#define S288_BOOT_HOME_TIMEOUT_MS 6000U  /* 从首个有效编码器反馈起计；超时退出归位不永久锁死 */
#ifndef S288_WATCHDOG_DISARM
#define S288_WATCHDOG_DISARM 0           /* 0: 树莓派看门狗超时保持最后有效角度不断力矩(防晃动)；1: 超时断力矩 */
#endif
#if S288_WATCHDOG_DISARM != 0 && S288_WATCHDOG_DISARM != 1
#error "S288_WATCHDOG_DISARM must be 0 or 1"
#endif
#define S288_BOOT_HOME_POS_TOL_RAD 0.00872665f /* 0.5° */
#define S288_BOOT_HOME_SPEED_TOL_RAD_S 0.03490659f /* 2°/s */
#ifndef S288_DIR_SIGN
#define S288_DIR_SIGN 1
#endif
#if S288_DIR_SIGN != 1 && S288_DIR_SIGN != -1
#error "S288_DIR_SIGN must be +1 or -1"
#endif

/* 底层公共配置，通常无需修改。PWM时基必须与CubeMX定时器一致。
 * MAX_ANGLE仅供兼容已有角度API；上面的各个状态直接使用脉宽。 */
#define SERVO_COUNT               3U
#define GRIPPER_FRAME_US          3003U  /* 1 MHz / 3003 = 333.0003 Hz */
#define SERVO_FRAME_US            20000U
#define SERVO_MIN_PULSE_US        500U
#define SERVO_CENTER_PULSE_US     1500U
#define SERVO_MAX_PULSE_US        2500U
#define SERVO_MAX_ANGLE_DEGREES   180U
#define SERVO_MAX_MOVE_MS         60000U

#if GRIPPER_MAX_US >= GRIPPER_FRAME_US
#error "PTK7462 pulse must fit its frame"
#endif
#if GRIPPER_MIN_US < SERVO_MIN_PULSE_US || GRIPPER_MAX_US > SERVO_MAX_PULSE_US || \
    GRIPPER_MIN_US >= GRIPPER_CENTER_US || GRIPPER_CENTER_US >= GRIPPER_MAX_US
#error "Invalid PTK7462 pulse limits or center"
#endif
#if GRIPPER_OPEN_US < GRIPPER_MIN_US || GRIPPER_OPEN_US > GRIPPER_MAX_US || \
    GRIPPER_CLOSE_US < GRIPPER_MIN_US || GRIPPER_CLOSE_US > GRIPPER_MAX_US
#error "Gripper state pulse must be within the channel pulse limits"
#endif
#if GIMBAL_UP_US < SERVO_MIN_PULSE_US || GIMBAL_UP_US > SERVO_MAX_PULSE_US || \
    GIMBAL_DOWN_US < SERVO_MIN_PULSE_US || GIMBAL_DOWN_US > SERVO_MAX_PULSE_US
#error "Gimbal state pulse must be within the channel pulse limits"
#endif
#if ARM_UP_US < SERVO_MIN_PULSE_US || ARM_UP_US > SERVO_MAX_PULSE_US || \
    ARM_DOWN_US < SERVO_MIN_PULSE_US || ARM_DOWN_US > SERVO_MAX_PULSE_US
#error "Arm state pulse must be within the channel pulse limits"
#endif


#if GRIPPER_BOOT_US < GRIPPER_MIN_US || GRIPPER_BOOT_US > GRIPPER_MAX_US || \
    GIMBAL_BOOT_US < SERVO_MIN_PULSE_US || GIMBAL_BOOT_US > SERVO_MAX_PULSE_US || \
    ARM_BOOT_US < SERVO_MIN_PULSE_US || ARM_BOOT_US > SERVO_MAX_PULSE_US
#error "Servo boot pulse must be within the channel pulse limits"
#endif

/* 4. MS901M 与零漂：时间 ms，角速度 rad/s，方差 (rad/s)^2 */
/* 0: wheel-only odometry, IMU RX/range queries/fusion disabled; 1: enable MS901M.
   Pin selection and all sensor code remain available in either build. */
#ifndef IMU_ENABLE
#define IMU_ENABLE 1
#endif
#if IMU_ENABLE != 0 && IMU_ENABLE != 1
#error "IMU_ENABLE must be 0 or 1"
#endif

/* USART3 pin selection. Change the default below, or override in the compiler
   defines. Rebuild/reflash after switching; only one pair is active. */
#define IMU_UART_PB10_PB11 0
#define IMU_UART_PC10_PC11 1
#ifndef IMU_UART_PINMAP
#define IMU_UART_PINMAP IMU_UART_PC10_PC11
#endif

/* ATK-MS901M link and planar zero-drift tuning. USART3 IOC: 115200 8N1. */
#define IMU_BAUDRATE 115200U
#define IMU_STALE_MS 250U
#define IMU_FRAME_TIMEOUT_MS 100U
#define IMU_RANGE_QUERY_MS 100U
/* Signed sensor axis nearest chassis up: +/-1=X, +/-2=Y, +/-3=Z.
 * Horizontal relocation preserves +X up. Heading is relative to the initial pose. */
#ifndef IMU_MOUNT_UP_AXIS
#define IMU_MOUNT_UP_AXIS 1
#endif
#if IMU_MOUNT_UP_AXIS == 0 || IMU_MOUNT_UP_AXIS < -3 || IMU_MOUNT_UP_AXIS > 3
#error "IMU_MOUNT_UP_AXIS must select a signed X, Y or Z axis"
#endif
/* Heading sign after projecting into the horizontal plane. */
#ifndef IMU_YAW_SIGN
#define IMU_YAW_SIGN 1
#endif
#if IMU_YAW_SIGN != 1 && IMU_YAW_SIGN != -1
#error "IMU_YAW_SIGN must be +1 or -1"
#endif
#define IMU_STILL_DWELL_MS 1000U
#define IMU_STILL_MIN_SAMPLES 40U
#define IMU_STILL_ACCEL_TOL_G 0.08
#define IMU_STILL_GRAVITY_RESIDUAL_G 0.10
#define IMU_STILL_GYRO_MAX_RAD_S 0.035
/* Stationary MS901M samples on this chassis reach about 0.004 rad/s RMS.
 * Keep headroom for noise while rejecting sustained motion/vibration. */
#define IMU_BIAS_VARIANCE_MAX 0.000036 /* (0.006 rad/s)^2 */
#define IMU_BIAS_TRACK_TAU_S 20.0
#define IMU_GYRO_WEIGHT 0.98
#define IMU_YAW_CORRECTION_TAU_S 0.5
#define IMU_RATE_FILTER_TAU_S 0.035
#define IMU_REFERENCE_DELTA_MARGIN_RAD 0.009
#define IMU_REFERENCE_RATE_MISMATCH_RAD_S 0.25
#define IMU_REFERENCE_MAX_INNOVATION_RAD 0.12
#define IMU_WHEEL_YAW_MISMATCH_RAD_S 0.12
#define IMU_MAG_TOL_FRACTION 0.25
#define IMU_QUAT_MAX_AGE_MS 100U
#define IMU_MAX_YAW_RATE_RAD_S 8.0

#define IMU_MIN_UP_COS 0.8660254037844386 /* cos(30 degrees) relative to mounting */
#define IMU_YAW_JUMP_MARGIN_RAD 0.05
#define IMU_BIAS_MAX_SAMPLES 10000U

#define IMU_RX_CAPACITY 512U
#define IMU_RX_CHUNK 64U
#define IMU_RX_BUDGET 256U
#define IMU_RANGE_REFRESH_MS 1000U
#define IMU_TX_TIMEOUT_MS 100U

/* 5. UART：波特率 bit/s，缓冲容量 byte */
/* USART1 high-rate Pi link: circular RX DMA, sampled by the 2ms service task.
   Set to 0 only for the retained interrupt-backend regression/fallback. */
#ifndef UART1_RX_DMA_ENABLE
#define UART1_RX_DMA_ENABLE 1
#endif
#define UART1_RX_DMA_CAPACITY 1024U
#define UART1_RX_READ_MAX 256U
#define UART1_BAUDRATE 921600U
/* Fail closed before an unobserved full revolution (11.11ms at 921600 8N1).
   The 1ms margin also covers HAL tick quantization. */
#define UART1_RX_POLL_LIMIT_MS ((UART1_RX_DMA_CAPACITY * 10000U / UART1_BAUDRATE) - 1U)
#define UART1_TX_CAPACITY 256U
#define UART2_TX_CAPACITY 256U
#define UART_DMA_CACHE_LINE 32U
#define UART_DMA_CACHE_BYTES(n) (((n) + UART_DMA_CACHE_LINE - 1U) & ~(UART_DMA_CACHE_LINE - 1U))

#if UART1_RX_DMA_CAPACITY < 512U || (UART1_RX_DMA_CAPACITY & (UART1_RX_DMA_CAPACITY - 1U))
#error "RX DMA capacity must be a power of two, at least 512 bytes"
#endif

#ifndef UART2_DEBUG_ENABLE
#define UART2_DEBUG_ENABLE 0 /* PD5/PD6 debug port can be re-enabled when needed. */
#endif
#define UART2_BAUDRATE 115200U
#define UART_TX_TIMEOUT_MS 100U
#define UART1_RX_BUFFER_SIZE 256U /* 中断备用后端；留一个空槽 */
#define UART2_RX_BUFFER_SIZE 256U
/* 6. 调度：周期 ms；任务栈按 StackType_t 字数填写，不是 byte */
#define APP_RTOS_IDLE_STACK_WORDS 256U
#define APP_RTOS_HEAP_BYTES 4096U
#define APP_RTOS_TICK_HZ 1000U
#define APP_RTOS_STACK_SAMPLE_MS 1000U
#define APP_RTOS_SERVICE_PERIOD_MS 2U
#define APP_RTOS_BACKGROUND_PERIOD_MS 10U
#define APP_RTOS_COMM_PERIOD_MS 2U

/* 任务资源与处理预算。控制优先级 > 服务 > 通信。 */
#define APP_CONTROL_STACK_WORDS 768U
#define APP_COMM_STACK_WORDS 768U
#define APP_SERVICE_STACK_WORDS 512U
#define APP_CONTROL_PRIORITY 5U
#define APP_COMM_PRIORITY 1U
#define APP_SERVICE_PRIORITY 2U
#define APP_CONTROL_DEADLINE_NUMERATOR 3U
#define APP_CONTROL_DEADLINE_DENOMINATOR 2U /* 允许 1.5 个采样周期 */
#define APP_DEBUG_RX_BUDGET 128U
/* 7. ASCII 命令缓存与半帧超时 */
#define CHASSIS_SERIAL_FRAME_CAPACITY 64U
#define CHASSIS_SERIAL_PARTIAL_TIMEOUT_MS 100U
#define PROTO_PARTIAL_TIMEOUT_MS 100U /* 二进制协议半帧超时 */

/* 8. 树莓派看门狗与状态上报周期 ms */
#define RPI_WATCHDOG_MS 200U
/* IMU updates odometry only by default. Opt in to lateral motor correction
 * only after the board is rigidly mounted and the heading is validated. */
#ifndef RPI_LATERAL_HOLD_ENABLE
#define RPI_LATERAL_HOLD_ENABLE 0
#endif
#define RPI_LATERAL_HOLD_KP 7.0
#define RPI_LATERAL_HOLD_KD 0.25
/* Lateral cross-coupling measured on the new board. Feedforward opposes
 * the observed yaw from the start of a pure strafe, in rad per lateral m. */
#define RPI_LATERAL_HOLD_FF_RAD_PER_M 1.1
#define RPI_LATERAL_HOLD_FF_MAX_RAD_S 0.11
/* Allow faster strafes more heading authority. At 60/100 mm/s the
 * wheel-fraction limit still gives the same cap as before. */
#define RPI_LATERAL_HOLD_MAX_RAD_S 0.90
#define RPI_LATERAL_HOLD_MAX_WHEEL_FRACTION 0.75
#define RPI_STATE_PERIOD_MS 20U
#define RPI_START_RETRY_MS 100U
#define START_KEY_DEBOUNCE_MS 30U
/* Direct PC navigation requires recent feedback and both IMU streams. */
#define RPI_NAV_FEEDBACK_MAX_MS 100U
#define RPI_NAV_IMU_MAX_MS 100U
#define RPI_NAV_MAX_MM_S 200
#define RPI_NAV_MAX_MRAD_S 350
/* Pi owns trajectory limits. The v3 decoder checks the wire speed range. */
/* Wire action 1 = UP/CLOSE; action 2 = DOWN/OPEN. Pulses and enable switch are in
   this file. Servo_Init applies OPEN/UP before the link starts. */

/* 9. 电压采样：参考电压 mV、实际分压倍率 */
/* Nominal VDDA; adjust to the measured ADC reference supply for calibration. */
#define D24A_ADC_REFERENCE_MV  3300U
#define D24A_VOLTAGE_DIVIDER   11U /* R13=10 kohm, R15=1 kohm. */

#define D24A_ADC_FULL_SCALE 65535U /* 对应 ADC_RESOLUTION_16B */
#define D24A_FILTER_DIVISOR 8U /* 一阶滤波：旧值占 7/8，四舍五入 */
#define VOLTAGE_STALE_MS 100U
/* 10. 遥测周期 ms；通道布局仍由协议头维护 */
#define MOTOR_TELEMETRY_PERIOD_MS 20U

#define TELEMETRY_ENABLE 1U
#define TELEMETRY_NATIVE_UNITS 1U
#define TELEMETRY_MOTION_ENABLE 1U
#define TELEMETRY_POSE_ENABLE 1U
#define MILEAGE_LOG_PERIOD_MS 50U
/* 11. 手动诊断：仅显式请求才启动；时间 ms，PWM 千分比 */
#define DIAGNOSTIC_IDLE_MIN_MS 1000U
#define DIAGNOSTIC_IDLE_MAX_RPM 3.0f
#define TUNING_DEFAULT_RPM 30.0f
#define TUNING_DEFAULT_VX_MPS 0.1f
#define TUNING_DURATION_MS 5000U
#define TUNING_RENEW_MS 100U
#define MOTOR_TEST_DUTY 200
#define MOTOR_TEST_RUN_MS 1000U
#define MOTOR_TEST_PAUSE_MS 300U
#define MOTOR_TEST_SAMPLE_MS 10U
#define MOTOR_TEST_RAMP_PER_MS 1U

/* 定时器参数：200MHz 内核，舵机/控制 1us 计数，电机 PWM 20kHz。
 * CubeMX 生成的基准保留；USER CODE 区在 HAL 初始化前应用这些宏。
 * 修改时基/引脚/系统时钟还需同步 IOC 并重新验收硬件。 */
#define APP_TIMER_KERNEL_HZ 200000000U
#define APP_TIMER_US_PRESCALER (APP_TIMER_KERNEL_HZ / 1000000U - 1U)
#define MOTOR_PWM_PRESCALER 0U
#define MOTOR_PWM_PERIOD 9999U
#define MOTOR_CONTROL_TIMER_PERIOD (MOTOR_PERIOD_MS * 1000U - 1U)
#define SERVO_TIMER_PRESCALER APP_TIMER_US_PRESCALER

/* 编译期拦截会破坏缓冲区/时序/硬件映射的设置。 */
#if MOTOR_PERIOD_MS < 1U || MOTOR_PERIOD_MS > 65U || MOTOR_SPEED_WINDOW_MS < 1U
#error "Invalid motor period/window"
#endif
#if MOTOR_COUNT != 4U || SERVO_COUNT != 3U
#error "Physical channel mapping requires four motors and three servo outputs"
#endif
#if APP_RTOS_SERVICE_PERIOD_MS >= UART1_RX_POLL_LIMIT_MS
#error "Service task must poll before the RX DMA observation deadline"
#endif
#if IMU_RX_CHUNK < 1U || IMU_RX_BUDGET < IMU_RX_CHUNK || IMU_RX_CAPACITY <= IMU_RX_CHUNK
#error "Invalid IMU receive budget/capacity"
#endif
#if D24A_FILTER_DIVISOR < 1U
#error "Voltage filter divisor must be positive"
#endif
#if (MOTOR_ENCODER_SIGN_A != 1 && MOTOR_ENCODER_SIGN_A != -1) || \
    (MOTOR_ENCODER_SIGN_B != 1 && MOTOR_ENCODER_SIGN_B != -1) || \
    (MOTOR_ENCODER_SIGN_C != 1 && MOTOR_ENCODER_SIGN_C != -1) || \
    (MOTOR_ENCODER_SIGN_D != 1 && MOTOR_ENCODER_SIGN_D != -1) || \
    (MOTOR_OUTPUT_SIGN_A != 1 && MOTOR_OUTPUT_SIGN_A != -1) || \
    (MOTOR_OUTPUT_SIGN_B != 1 && MOTOR_OUTPUT_SIGN_B != -1) || \
    (MOTOR_OUTPUT_SIGN_C != 1 && MOTOR_OUTPUT_SIGN_C != -1) || \
    (MOTOR_OUTPUT_SIGN_D != 1 && MOTOR_OUTPUT_SIGN_D != -1)
#error "Motor polarity must be +1 or -1"
#endif
#if APP_CONTROL_DEADLINE_DENOMINATOR < 1U || APP_RTOS_TICK_HZ != 1000U
#error "Invalid control deadline or RTOS tick (application uses millisecond ticks)"
#endif
#if APP_RTOS_SERVICE_PERIOD_MS < 1U || APP_RTOS_BACKGROUND_PERIOD_MS < 1U || APP_RTOS_COMM_PERIOD_MS < 1U
#error "Task periods must be positive"
#endif
#if UART1_TX_CAPACITY % UART_DMA_CACHE_LINE || UART2_TX_CAPACITY % UART_DMA_CACHE_LINE
#error "TX buffers must occupy complete cache lines"
#endif
#endif

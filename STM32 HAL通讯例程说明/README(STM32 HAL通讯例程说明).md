# Unitree J288 / S288 Digital Servo STM32 HAL Demo
> Official communication demo for Unitree J288/S288 integrated brushless joint servo, based on STM32F413RGT6 HAL library, support 6Mbps half-duplex bus communication.

Product Official Page: https://www.unitree.com/en/DigitalServo

## 1. Product Introduction & Model Difference
Unitree YS-342026 series integrated digital servo, built-in brushless motor, precision reducer, dual absolute encoders, temperature sensor, support torque/position/speed hybrid closed-loop control.

| Model | Gear Material | Shell | Rated Voltage | Max Stall Torque | Scenarios |
|-------|---------------|-------|---------------|------------------|-----------|
| S288  | Engineering Plastic | Plastic | 12.6V | 0.2Nm | DIY, Education, Light-load Demo |
| J288  | Steel Gear | Aluminum Alloy | 25.2V | 1.5Nm | Humanoid Robot, Robotic Arm, Long-term High-load Operation |

### Key Specs
- Baudrate: 6,000,000 bps
- Communication: Half-duplex TTL multi-drop bus (8N1)
- Gear Ratio: 288.35:1
- Encoder: 15bit rotor + output dual absolute encoder
- Max Motor ID: 0 ~ 15 (Up to 16 servos on one bus)
- Overheat Protection: Driver board shutdown @90℃, winding protection @120℃

## 2. Hardware Requirements
### 2.1 MCU Requirements
- Native chip: STM32F413RGT6
- Porting suggestion: MCU with hardware FPU (F4/F7/H7 series recommended)
- UART Mandatory: Support 6Mbps high baud rate
- Bus Mode: Half-duplex single-wire bus (need TTL to single bus adapter board)

### 2.2 Wiring Definition
| Adapter Pin | STM32 IO | Description |
|-------------|----------|-------------|
| TX/RX       | PA9      | Shared transmit/receive for half-duplex bus |
| GND         | GND      | Common ground (MANDATORY for multi-servo bus) |

> Note: All servos and MCU must share the same GND to avoid communication packet loss.

## 3. Project Directory Structure
```
J288-S288_ComDemo/
├── Application/
│   ├── MDK-ARM/               # Keil MDK project file
│   └── User/
│       ├── Core/
│       │   ├── main.c         # Main logic & debug entry
│       │   ├── gpio.c         # GPIO initialization
│       │   ├── usart_it.c     # 6Mbps UART interrupt driver
│       │   └── stm32f4xx_hal_msp.c
│       └── App/
│           └── protocol.c     # Unitree servo communication protocol encapsulation
├── Drivers/
│   ├── STM32F4xx_HAL_Driver/  # STM32 official HAL library
│   └── CMSIS/
└── README.md                  # This document
```

## 4. Compile, Flash & Debug Operation Flow
### Step 1: Build Project
Open `J288-S288_ComDemo.uvprojx` with Keil MDK, click **Build** to compile all source code.

### Step 2: Flash Firmware to MCU
Connect ST-Link/J-Link debugger, click **Download** to program firmware into MCU flash.

### Step 3: Enter Debug Mode
Click Debug button to launch online debugging view.

### Step 4: Open Watch Window for Variable Monitoring
Menu bar: `View` → `Watch Windows` → `Watch 1`
Add two core structs to watch list:
1. `cmd`: Host control command struct (send to servo)
2. `data`: Servo feedback status struct (receive from servo)

### Step 5: Run Program
Click the **Run** button in debug toolbar to start cyclic communication.

## 5. Core Struct Variable Explanation
### 5.1 Send Command Struct `cmd` (Host Output)
| Variable | Type | Range | Description |
|----------|------|-------|-------------|
| id | ushort | 0~15 | Target servo bus ID |
| mode | ushort | 0/1 | Work mode: 0=Stop, 1=Hybrid closed-loop run |
| timeout | ushort | 0~65535 | Communication timeout counter |
| outputTor | float | -36.909 ~ 36.908 | Target output torque (N·m) |
| outputSpd | float | -278.902 ~ 278.902 | Target output speed (rad/s) |
| outputPos | float | -1428.019 ~ 1428.019 | Target output position (rad) |
| Kp | float | 0 ~ 2128.523 | Stiffness proportional gain |
| Kd | float | 0 ~ 21.285 | Damping differential gain |
| motor_send_data | struct | - | Raw serial transmit packet buffer |

### 5.2 Servo Feedback Struct `data` (Device Upload)
| Variable | Type | Description |
|----------|------|-------------|
| xlen | ushort | Length of feedback data packet |
| motor_id | uchar | ID of current feedback servo |
| mode | uchar | Actual running mode of servo |
| timeout | ushort | Communication timeout counter (key connection indicator) |
| Temp | char | Motor winding temperature |
| sensor | uchar | Internal sensor status flag |
| vol | float | Servo supply voltage |
| MError | uint | Hardware error code |
| MWarn | ushort | Warning status flag |
| ExPos/outputTor/outputSpd | float | Real output position / torque / speed |
| correct | int | Communication frame check flag |
| motor_recv_data | struct | Raw serial receive packet buffer |

### Communication Connection Judgment
- Normal Connection: `data.timeout = 0`, position/speed/temp values refresh continuously
- Disconnected / Wiring Error: `data.timeout` increases constantly without refresh

## 6. Basic Servo Control Demo
### 6.1 Constant Speed Rotation
Modify parameters in Watch 1 window:
1. `cmd.mode = 1` — Enable hybrid closed-loop control
2. `cmd.Kd = 1` — Set damping coefficient
3. `cmd.outputSpd = 0.5` — Set constant output speed

Servo will rotate stably, `data.outputSpd` will lock around 0.5.

### 6.2 Stop Servo
Set `cmd.mode = 0`, servo stops and holds torque lock.

## 7. Full Parameter Value Range
| Parameter | Min ~ Max | Function |
|-----------|-----------|----------|
| id | 0 ~ 15 | Unique bus ID for each servo |
| mode | 0 / 1 | 0 = Stop lock; 1 = Torque/Pos/Speed hybrid control |
| timeout | 0 ~ 65535 | Timeout protection counter |
| outputTor | -36.909 ~ 36.908 | Output shaft target torque (N·m) |
| outputSpd | -278.902 ~ 278.902 | Output shaft target speed (rad/s) |
| outputPos | -1428.019 ~ 1428.019 | Output shaft target angle (rad) |
| Kp | 0 ~ 2128.523 | Stiffness proportional coefficient |
| Kd | 0 ~ 21.285 | Damping differential coefficient |

## 8. Porting Guide
1. MCU Migration: Must enable hardware FPU, otherwise floating-point control will lag and communication fails
2. UART Replacement: Modify initialization in `usart_it.c`, ensure UART clock supports 6Mbps baud rate
3. Multi-servo Control: Cycle update `cmd.id` to control multiple servos on single bus
4. Bus Adapter: TTL single-wire transceiver module is required, cannot connect TX/RX directly to servo

## 9. Troubleshooting Common Issues
### 9.1 `data.timeout` keeps increasing, no data refresh
- Check GND common ground connection
- Check TX/RX wiring reversal
- Verify servo input voltage matches model spec
- Confirm UART baud rate configured to 6Mbps

### 9.2 Servo does not respond to control command
- Check `cmd.mode` is set to 1
- Voltage mismatch: J288 requires 25.2V minimum, S288 supports 6.4V~12.6V

### 9.3 Feedback value severe jitter
- Increase `Kd` damping coefficient
- Add shielding cable for long bus wire
- Optimize power supply to reduce voltage ripple

## 10. License
This demo is provided by Unitree for non-commercial learning, research and education purposes.
For commercial mass production usage, please contact Unitree official team for formal authorization.

## Contact
Official Product Page: https://www.unitree.com/en/DigitalServo
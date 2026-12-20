/*
 * Unitree S288 single-wire test image for STM32H743 (stand-alone, not the production firmware).
 *
 * Bus: UART5 half-duplex on PB13 (AF14), 6 Mbps 8N1. Kernel clock: PLL2Q = 96 MHz so BRR = 16 exact.
 * The host (tests/s288_20261128/host/s288_test.py) reads/writes the s288_dbg block over SWD.
 */
#include "stm32h7xx_hal.h"
#include "s288_protocol.h"
#include <string.h>

#define S288_MAGIC 0x53323838u
#define S288_PORT UART5
#define S288_GPIO GPIOB
#define S288_PIN GPIO_PIN_13

/* Software limits for anything the host writes (S288 max stall torque = 0.2 N.m). */
#define LIM_KP 10.0f
#define LIM_KD 2.0f
#define LIM_TOR 0.2f
#define LIM_SPD 10.0f

/* Every field is 32 bit so the layout is padding-free; keep in sync with host/s288_test.py. */
typedef struct
{
    uint32_t magic;       /* 0  */
    uint32_t ctl_id;      /* 1  0..14, 0xFF = scan all ids */
    uint32_t ctl_mode;    /* 2  0 lock, 1 hybrid closed loop */
    uint32_t ctl_timeout; /* 3  */
    float ctl_tor;        /* 4  N.m */
    float ctl_spd;        /* 5  rad/s */
    float ctl_pos;        /* 6  rad (output shaft, absolute since servo power-up) */
    float ctl_kp;         /* 7  */
    float ctl_kd;         /* 8  */
    uint32_t tx_count;    /* 9  */
    uint32_t rx_ok;       /* 10 */
    uint32_t crc_err;     /* 11 frames with FC EE header but bad CRC */
    uint32_t no_reply;    /* 12 */
    uint32_t rx_bytes;    /* 13 total bytes seen, incl. own echo */
    uint32_t last_rx_len; /* 14 */
    uint32_t reply_mask;  /* 15 bit n set once id n answered */
    uint32_t uart_err;    /* 16 sticky ISR ORE/NE/FE/PE bits */
    uint32_t brr;         /* 17 */
    uint32_t kernel_hz;   /* 18 */
    uint32_t last_id;     /* 19 */
    uint32_t fb_valid;    /* 20 */
    uint32_t fb_id;       /* 21 */
    uint32_t fb_mode;     /* 22 */
    uint32_t fb_timeout;  /* 23 */
    int32_t fb_temp;      /* 24 */
    uint32_t fb_sensor;   /* 25 */
    float fb_vol;         /* 26 */
    uint32_t fb_merror;   /* 27 */
    uint32_t fb_mwarn;    /* 28 */
    float fb_expos;       /* 29 */
    float fb_tor;         /* 30 */
    float fb_spd;         /* 31 */
    float fb_pos;         /* 32 */
    uint8_t tx_packet[20];/* 33..37 */
    uint8_t rx_raw[32];   /* 38..45 last 26-byte valid frame */
    uint32_t loops;       /* 46 */
    uint32_t echo_bytes;  /* 47 bytes received while transmitting */
} S288Debug;

volatile S288Debug s288_dbg;

static UART_HandleTypeDef huart5;
static MotorCmd_t cmd;
static MotorData_t fbk;
static uint8_t rxbuf[96];

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void HAL_UART_MspInit(UART_HandleTypeDef *h)
{
    GPIO_InitTypeDef g = {0};
    if (h->Instance == UART5)
    {
        __HAL_RCC_UART5_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();
        g.Pin = S288_PIN;
        g.Mode = GPIO_MODE_AF_OD;
        g.Pull = GPIO_PULLUP;
        g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        g.Alternate = GPIO_AF14_UART5;
        HAL_GPIO_Init(S288_GPIO, &g);
    }
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    RCC_PeriphCLKInitTypeDef per = {0};

    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_DIV1;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM = 4;
    osc.PLL.PLLN = 50;
    osc.PLL.PLLP = 2;
    osc.PLL.PLLQ = 2;
    osc.PLL.PLLR = 2;
    osc.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
    osc.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
    osc.PLL.PLLFRACN = 0;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 |
                    RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.SYSCLKDivider = RCC_SYSCLK_DIV1;
    clk.AHBCLKDivider = RCC_HCLK_DIV2;
    clk.APB3CLKDivider = RCC_APB3_DIV2;
    clk.APB1CLKDivider = RCC_APB1_DIV2;
    clk.APB2CLKDivider = RCC_APB2_DIV2;
    clk.APB4CLKDivider = RCC_APB4_DIV2;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) Error_Handler();

    /* PLL2: 64 MHz HSI / 4 * 30 = 480 MHz VCO, Q = /5 = 96 MHz -> UART5 kernel clock. */
    per.PeriphClockSelection = RCC_PERIPHCLK_UART5;
    per.PLL2.PLL2M = 4;
    per.PLL2.PLL2N = 30;
    per.PLL2.PLL2P = 2;
    per.PLL2.PLL2Q = 5;
    per.PLL2.PLL2R = 2;
    per.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
    per.PLL2.PLL2VCOSEL = RCC_PLL2VCOWIDE;
    per.PLL2.PLL2FRACN = 0;
    per.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_PLL2;
    if (HAL_RCCEx_PeriphCLKConfig(&per) != HAL_OK) Error_Handler();
}

static void Uart5_Init(void)
{
    PLL2_ClocksTypeDef pll2 = {0};
    huart5.Instance = S288_PORT;
    huart5.Init.BaudRate = 6000000;
    huart5.Init.WordLength = UART_WORDLENGTH_8B;
    huart5.Init.StopBits = UART_STOPBITS_1;
    huart5.Init.Parity = UART_PARITY_NONE;
    huart5.Init.Mode = UART_MODE_TX_RX;
    huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart5.Init.OverSampling = UART_OVERSAMPLING_16;
    huart5.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart5.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    if (HAL_HalfDuplex_Init(&huart5) != HAL_OK) Error_Handler();
    if (HAL_UARTEx_EnableFifoMode(&huart5) != HAL_OK) Error_Handler();
    /* Leave bus released (open-drain, TX off, RX on) while idle. */
    S288_PORT->CR1 = (S288_PORT->CR1 & ~USART_CR1_TE) | USART_CR1_RE;
    s288_dbg.brr = S288_PORT->BRR;
    HAL_RCCEx_GetPLL2ClockFreq(&pll2);
    s288_dbg.kernel_hz = pll2.PLL2_Q_Frequency;
}

static inline float clampf(float v, float lo, float hi)
{
    if (!(v >= lo)) return lo; /* also maps NaN to lo */
    return v > hi ? hi : v;
}

/* Look for a valid FC EE frame anywhere in the capture (own echo is skipped). Returns 1 on valid frame. */
static int find_reply(uint32_t n)
{
    int saw_bad = 0;
    for (uint32_t i = 0; i + 26 <= n; i++)
    {
        if (rxbuf[i] != 0xFC || rxbuf[i + 1] != 0xEE) continue;
        memcpy(&fbk.motor_recv_data.head[0], &rxbuf[i], 26);
        fbk.rxlen = 26;
        extract_data(&fbk);
        if (fbk.correct)
        {
            memcpy((void *)s288_dbg.rx_raw, &rxbuf[i], 26);
            return 1;
        }
        saw_bad = 1;
    }
    if (saw_bad) s288_dbg.crc_err++;
    return 0;
}

static int exchange(uint32_t id)
{
    uint32_t n = 0;

    cmd.id = id;
    cmd.mode = s288_dbg.ctl_mode ? 1 : 0;
    cmd.timeout = s288_dbg.ctl_timeout ? 1 : 0;
    cmd.outputTor = clampf(s288_dbg.ctl_tor, -LIM_TOR, LIM_TOR);
    cmd.outputSpd = clampf(s288_dbg.ctl_spd, -LIM_SPD, LIM_SPD);
    cmd.outputPos = s288_dbg.ctl_pos;
    cmd.Kp = clampf(s288_dbg.ctl_kp, 0.0f, LIM_KP);
    cmd.Kd = clampf(s288_dbg.ctl_kd, 0.0f, LIM_KD);
    if (!cmd.mode)
    {
        cmd.outputTor = 0;
        cmd.outputSpd = 0;
        cmd.Kp = 0;
        cmd.Kd = 0;
    }
    modify_data(&cmd);
    memcpy((void *)s288_dbg.tx_packet, &cmd.motor_send_data, 20);
    memset(rxbuf, 0, sizeof(rxbuf));

    /* Switch to TX-only (RE=0 avoids self-echo) with push-pull drive for crisp 6 Mbps edges. */
    CLEAR_BIT(S288_PORT->CR1, USART_CR1_RE);
    while (S288_PORT->ISR & USART_ISR_RXNE_RXFNE) (void)S288_PORT->RDR;
    S288_PORT->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF | USART_ICR_IDLECF;
    S288_GPIO->OTYPER &= ~S288_PIN;
    SET_BIT(S288_PORT->CR1, USART_CR1_TE);
    while (!(S288_PORT->ISR & USART_ISR_TEACK)) {}

    const uint8_t *tx = (const uint8_t *)&cmd.motor_send_data;
    for (int i = 0; i < 20; i++)
    {
        while (!(S288_PORT->ISR & USART_ISR_TXE_TXFNF)) {}
        S288_PORT->TDR = tx[i];
    }
    while (!(S288_PORT->ISR & USART_ISR_TC)) {}

    /* Immediately release bus: open-drain + TX off + RX on. */
    S288_PORT->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF | USART_ICR_IDLECF;
    S288_GPIO->OTYPER |= S288_PIN;
    S288_PORT->CR1 = (S288_PORT->CR1 & ~USART_CR1_TE) | USART_CR1_RE;
    s288_dbg.tx_count++;

    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 4u)
    {
        uint32_t isr = S288_PORT->ISR;
        if (isr & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE))
        {
            s288_dbg.uart_err |= isr & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE);
            S288_PORT->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;
        }
        while (S288_PORT->ISR & USART_ISR_RXNE_RXFNE)
        {
            uint8_t b = (uint8_t)S288_PORT->RDR;
            if (n < sizeof(rxbuf)) rxbuf[n++] = b;
        }
        if (S288_PORT->ISR & USART_ISR_IDLE)
        {
            S288_PORT->ICR = USART_ICR_IDLECF;
            if (n >= 26u) break;
        }
        if (n >= sizeof(rxbuf)) break;
    }

    int ok = (n >= 26u) ? find_reply(n) : 0;
    if (!ok && n > 0u && !s288_dbg.fb_valid)
    {
        uint32_t cp = n < 32u ? n : 32u;
        memset((void *)s288_dbg.rx_raw, 0, 32u);
        memcpy((void *)s288_dbg.rx_raw, rxbuf, cp);
    }
    s288_dbg.echo_bytes = 0;
    s288_dbg.rx_bytes += n;
    s288_dbg.last_rx_len = n;
    s288_dbg.last_id = id;
    return ok;
}

static void publish(void)
{
    s288_dbg.fb_valid = 1;
    s288_dbg.fb_id = fbk.motor_id;
    s288_dbg.fb_mode = fbk.mode;
    s288_dbg.fb_timeout = fbk.timeout;
    s288_dbg.fb_temp = fbk.Temp;
    s288_dbg.fb_sensor = fbk.sensor;
    s288_dbg.fb_vol = fbk.vol;
    s288_dbg.fb_merror = fbk.MError;
    s288_dbg.fb_mwarn = fbk.MWarn;
    s288_dbg.fb_expos = fbk.ExPos;
    s288_dbg.fb_tor = fbk.outputTor;
    s288_dbg.fb_spd = fbk.outputSpd;
    s288_dbg.fb_pos = fbk.outputPos;
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    s288_dbg.magic = S288_MAGIC;
    s288_dbg.ctl_id = 0xFF;
    s288_dbg.ctl_mode = 0;
    s288_dbg.ctl_timeout = 0;
    Uart5_Init();

    uint32_t scan_id = 0;
    while (1)
    {
        uint32_t id = s288_dbg.ctl_id;
        if (id == 0xFF)
        {
            id = scan_id;
            scan_id = (scan_id + 1) % 15;
        }
        else if (id > 14)
        {
            id = 14;
        }

        if (exchange(id))
        {
            s288_dbg.rx_ok++;
            s288_dbg.reply_mask |= 1u << id;
            publish();
        }
        else
        {
            s288_dbg.no_reply++;
        }
        s288_dbg.loops++;
        HAL_Delay(1);
    }
}

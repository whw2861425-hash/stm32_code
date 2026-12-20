#include "app_rtos.h"
#include "FreeRTOS.h"
#include "task.h"
#ifdef RTOS_HOST_TEST
#include "rtos_mock_hal.h"
#else
#include "main.h"
#include "tim.h"
#endif
#include "motor_driver.h"
#include "motor_feedback.h"
#include "motor_tuning_example.h"
#include "motor_telemetry.h"
#ifndef RTOS_HOST_TEST
#include "debug_uart.h"
#include "s288_servo.h"
#include "servo.h"
#include "voltage_monitor.h"
#endif
#include "chassis_command.h"
#include "chassis_serial.h"
#include "rpi_link.h"
#include "fused_odometry.h"
#include "mileage_log.h"
#ifndef RTOS_HOST_TEST
#include "imu_uart.h"
#endif

volatile AppRTOSStats g_rtos_stats;
volatile ChassisPose g_chassis_pose;
volatile uint32_t g_chassis_pose_epoch;
volatile OdometryFeedback g_odometry_feedback;
volatile WheelSpinReport g_wheel_spin_report;
volatile uint32_t g_chassis_pose_reset_request;
volatile ChassisResult g_chassis_pose_reset_result = CHASSIS_OK;
static FusedOdometry fused_odometry;
#if UART2_DEBUG_ENABLE
static uint32_t service_stop_seen;
#endif
static uint8_t stack_sampled;
static uint32_t last_stack_sample_ms;
static uint8_t background_sampled;
static uint32_t last_background_ms;
static StaticTask_t control_tcb, comm_tcb, service_tcb, idle_tcb;
static StackType_t control_stack[APP_CONTROL_STACK_WORDS], comm_stack[APP_COMM_STACK_WORDS],
    service_stack[APP_SERVICE_STACK_WORDS];
static StackType_t idle_stack[configMINIMAL_STACK_SIZE];
static TaskHandle_t control_task, comm_task, service_task;
static volatile uint16_t sampled[4];
static volatile uint32_t sample_cycles;
static uint32_t last_irq_cycles;

void AppRTOS_Fatal(void)
{
  __disable_irq();
  Motor_EmergencyStop();
  for (;;) {
  }
}
#ifdef RTOS_HOST_TEST
void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
  (void)task;
  (void)name;
  AppRTOS_Fatal();
}
#endif
void vApplicationGetIdleTaskMemory(StaticTask_t **tcb, StackType_t **stack, uint32_t *size)
{
  *tcb = &idle_tcb;
  *stack = idle_stack;
  *size = configMINIMAL_STACK_SIZE;
}
#if configUSE_TIMERS
void vApplicationGetTimerTaskMemory(StaticTask_t **tcb, StackType_t **stack, uint32_t *size)
{
  static StaticTask_t timer_tcb;
  static StackType_t timer_stack[configTIMER_TASK_STACK_DEPTH];
  *tcb = &timer_tcb;
  *stack = timer_stack;
  *size = configTIMER_TASK_STACK_DEPTH;
}
#endif

void AppRTOS_TimerISR(const uint16_t counts[4])
{
  BaseType_t wake = pdFALSE;
  uint32_t now = DWT->CYCCNT;
  if (!control_task)
    return;
  RPiLink_WatchdogTick(HAL_GetTick());
  /* Independent of the task: a missing completion or a delayed timer IRQ
     immediately forces PWM low and latches a timing fault. Never replay a
     backlog as if several samples had been taken at the same instant. */
  if (g_rtos_stats.sample_seq != g_rtos_stats.completed_seq ||
      (uint32_t)(now - last_irq_cycles) > SystemCoreClock / 1000U * MOTOR_PERIOD_MS *
                                              APP_CONTROL_DEADLINE_NUMERATOR /
                                              APP_CONTROL_DEADLINE_DENOMINATOR) {
    ++g_rtos_stats.overruns;
    Motor_LatchTimingFault();
  }
  last_irq_cycles = sample_cycles = now;
  for (unsigned i = 0; i < 4; ++i)
    sampled[i] = counts[i];
  ++g_rtos_stats.sample_seq;
  vTaskNotifyGiveFromISR(control_task, &wake);
  portYIELD_FROM_ISR(wake);
}
static void run_pending_control(void)
{
  uint16_t counts[4];
  uint32_t key = __get_PRIMASK(), start, latency, elapsed;
  __disable_irq();
  start = DWT->CYCCNT;
  latency = start - sample_cycles;
  for (unsigned i = 0; i < 4; ++i)
    counts[i] = sampled[i];
  Motor_RunControlStep(counts);
  g_rtos_stats.completed_seq = g_rtos_stats.sample_seq;
  elapsed = DWT->CYCCNT - start;
  g_rtos_stats.control_cycles = elapsed;
  if (elapsed > g_rtos_stats.control_max_cycles)
    g_rtos_stats.control_max_cycles = elapsed;
  if (latency > g_rtos_stats.latency_max_cycles)
    g_rtos_stats.latency_max_cycles = latency;
  __set_PRIMASK(key);
}
#ifdef RTOS_HOST_TEST
void AppRTOS_TestStep(void)
{
  run_pending_control();
}
#endif
static void control_entry(void *argument)
{
  (void)argument;
  last_irq_cycles = DWT->CYCCNT;
  __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
  if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
    AppRTOS_Fatal();
  for (;;) {
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    run_pending_control();
  }
}
static void communication_entry(void *argument)
{
  TickType_t last = xTaskGetTickCount();
  (void)argument;
  for (;;) {
#if S288_ENABLE && !defined(RTOS_HOST_TEST)
    S288_Process(); /* UART5 PB13 6Mbps half-duplex S288 (500Hz, non-IRQ-blocking). */
#endif
    if (UART2_DEBUG_ENABLE) {
      MotorTelemetry_Process(); /* Debug USART2: JustFloat unless CSV selected. */
      MileageLog_Process();
    }
    RPiLink_Transmit(); /* Pi USART1: independent 50Hz binary state. */
    vTaskDelayUntil(&last, pdMS_TO_TICKS(APP_RTOS_COMM_PERIOD_MS));
  }
}
/* 里程计状态只由 service 任务修改；通信任务只读取发布后的快照。 */
static void update_odometry(const MotorSnapshot *snapshot)
{
  int reset_applied = 0;
  if (g_chassis_odom_reset_request) {
    g_chassis_odom_reset_request = 0;
    g_chassis_pose_reset_request = 1;
  }
  if (g_chassis_pose_reset_request) {
    g_chassis_pose_reset_request = 0;
    g_chassis_pose_reset_result = MotorFeedback_IsStopped(snapshot, ODOM_RESET_MAX_RPM)
                                      ? FusedOdometry_Reset(&fused_odometry, snapshot)
                                      : CHASSIS_BUSY;
    reset_applied = g_chassis_pose_reset_result == CHASSIS_OK;
  }
#if IMU_ENABLE
  MS901MSample imu;
  uint32_t imu_key = __get_PRIMASK();
  __disable_irq();
  imu = g_imu_sample;
  __set_PRIMASK(imu_key);
  (void)FusedOdometry_Update(&fused_odometry, snapshot, &imu, HAL_GetTick());
#else
  (void)FusedOdometry_Update(&fused_odometry, snapshot, NULL, HAL_GetTick());
#endif
  /* 三角函数和融合计算不关中断；仅最终发布保持原子性。 */
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  g_chassis_pose = fused_odometry.feedback.pose;
  g_odometry_feedback = fused_odometry.feedback;
  g_wheel_spin_report = fused_odometry.spin.report;
  if (reset_applied)
    ++g_chassis_pose_epoch;
  __set_PRIMASK(key);
}

static void background_step(uint32_t now_ms)
{
  uint32_t start = DWT->CYCCNT;
  MotorSnapshot snapshot;
  last_background_ms = now_ms;
  background_sampled = 1;
#if IMU_ENABLE
  IMU_Process();
#endif
  if (Motor_GetFeedback(&snapshot) == MOTOR_OK)
    update_odometry(&snapshot);
  VoltageMonitor_RequestSample();
  g_rtos_stats.background_cycles = DWT->CYCCNT - start;
  if (g_rtos_stats.background_cycles > g_rtos_stats.background_max_cycles)
    g_rtos_stats.background_max_cycles = g_rtos_stats.background_cycles;
  ++g_rtos_stats.background_runs;
}

/* 栈水位扫描属于诊断，独立于里程计频率，避免每个控制周期重复扫描。 */
static void sample_stack_usage(uint32_t now_ms)
{
  if (stack_sampled && (uint32_t)(now_ms - last_stack_sample_ms) < APP_RTOS_STACK_SAMPLE_MS)
    return;
  g_rtos_stats.control_stack_words = uxTaskGetStackHighWaterMark(control_task);
  g_rtos_stats.communication_stack_words = uxTaskGetStackHighWaterMark(comm_task);
  g_rtos_stats.service_stack_words = uxTaskGetStackHighWaterMark(service_task);
  g_rtos_stats.stack_sample_ms = now_ms;
  last_stack_sample_ms = now_ms;
  ++g_rtos_stats.stack_samples;
  stack_sampled = 1;
}

static void service_step(void)
{
  uint32_t start = DWT->CYCCNT;
  RPiLink_Service();
#if UART2_DEBUG_ENABLE
  uint8_t bytes[APP_DEBUG_RX_BUDGET];
  uint32_t epoch;
  Chassis_SerialSetMotionAllowed((uint8_t)RPiLink_DebugMotionAllowed());
  if (service_stop_seen != g_motor_stop_generation) {
    (void)UART2_DiscardReceive();
    service_stop_seen = g_motor_stop_generation;
  }
  uint16_t count = UART2_ReadStream(bytes, sizeof bytes, &epoch);
  Chassis_SerialPoll(HAL_GetTick(), epoch);
  if (count)
    Chassis_ReceiveBytes(bytes, count);
#endif
  /* RX, debugger mailboxes and bounded test clients have one task owner. */
  Motor_Process();
  MotorTuningExample_Process();
#if UART2_DEBUG_ENABLE
  if (service_stop_seen != g_motor_stop_generation) {
    epoch = UART2_DiscardReceive();
    service_stop_seen = g_motor_stop_generation;
  }
  Chassis_SerialPoll(HAL_GetTick(), epoch);
#endif
  Servo_Process();
  g_rtos_stats.service_cycles = DWT->CYCCNT - start;
  if (g_rtos_stats.service_cycles > g_rtos_stats.service_max_cycles)
    g_rtos_stats.service_max_cycles = g_rtos_stats.service_cycles;
  ++g_rtos_stats.service_runs;
  uint32_t now_ms = HAL_GetTick();
  if (!background_sampled ||
      (uint32_t)(now_ms - last_background_ms) >= APP_RTOS_BACKGROUND_PERIOD_MS ||
      g_chassis_pose_reset_request || g_chassis_odom_reset_request) {
    background_step(now_ms);
  }
  if (!stack_sampled || g_motor_feedback.mode == MOTOR_IDLE)
    sample_stack_usage(now_ms);
}
#ifdef RTOS_HOST_TEST
void AppRTOS_TestServiceStep(void)
{
  service_step();
}
#endif
static void service_entry(void *argument)
{
  TickType_t last = xTaskGetTickCount();
  (void)argument;
  for (;;) {
    /* Sole owner of debugger/test mailboxes. RTOS control may preempt it. */
    service_step();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(APP_RTOS_SERVICE_PERIOD_MS));
  }
}
void AppRTOS_Init(void)
{
  FusedOdometry_Init(&fused_odometry);
  IMU_Init();
#if UART2_DEBUG_ENABLE
  MileageLog_Init();
  Chassis_SerialInit();
  service_stop_seen = g_motor_stop_generation;
#endif
  RPiLink_Init();
  stack_sampled = 0;
  background_sampled = 0;
  g_chassis_pose = fused_odometry.feedback.pose;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  g_rtos_stats.core_clock_hz = SystemCoreClock;
  control_task = xTaskCreateStatic(control_entry, "motor_control", APP_CONTROL_STACK_WORDS, NULL,
                                   APP_CONTROL_PRIORITY, control_stack, &control_tcb);
  comm_task = xTaskCreateStatic(communication_entry, "serial", APP_COMM_STACK_WORDS, NULL,
                                APP_COMM_PRIORITY, comm_stack, &comm_tcb);
  service_task = xTaskCreateStatic(service_entry, "service", APP_SERVICE_STACK_WORDS, NULL,
                                   APP_SERVICE_PRIORITY, service_stack, &service_tcb);
  configASSERT(control_task && comm_task && service_task);
}
void AppRTOS_Start(void)
{
  AppRTOS_Init();
  vTaskStartScheduler();
  AppRTOS_Fatal();
}

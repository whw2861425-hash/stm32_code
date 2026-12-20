#include "imu_uart.h"
#ifndef UART_HOST_TEST
#include "usart.h"
#endif
static volatile uint8_t ring[IMU_RX_CAPACITY];
/* Timestamp each received byte, so queued packets cannot become "fresh" merely
   because a delayed service pass parses them. Not on the 2 KiB service stack. */
static volatile uint32_t received_ms[IMU_RX_CAPACITY];
static volatile uint16_t head, tail;
static volatile uint32_t epoch;
static uint8_t rx_byte, query_reg = 3;
static uint8_t query_frame[6];
static uint32_t seen_epoch, last_query, query_started;
volatile MS901MSample g_imu_sample;
MS901MParser g_ms901m_parser;
volatile uint32_t g_imu_rx_bytes, g_imu_rx_dropped, g_imu_rx_errors;
volatile uint32_t g_imu_baudrate = IMU_BAUDRATE, g_imu_detected_baud;
volatile uint32_t g_imu_queries, g_imu_tx_errors;
volatile uint32_t g_imu_sample_age_ms = UINT32_MAX;
volatile uint8_t g_imu_online;
HAL_StatusTypeDef IMUUART_StartReceive(void)
{
  return IMU_ENABLE ? HAL_UART_Receive_IT(&huart3, &rx_byte, 1) : HAL_OK;
}
static void gap(void)
{
  g_imu_rx_dropped += (uint16_t)((head + IMU_RX_CAPACITY - tail) % IMU_RX_CAPACITY);
  tail = head;
  ++epoch;
}
void IMUUART_RxCpltCallback(UART_HandleTypeDef *h)
{
  if (!IMU_ENABLE || h->Instance != USART3 || h->ErrorCode != HAL_UART_ERROR_NONE)
    return;
  ++g_imu_rx_bytes;
  uint16_t next = (uint16_t)((head + 1U) % IMU_RX_CAPACITY);
  if (next == tail) {
    gap();
    ++g_imu_rx_dropped;
  } else {
    ring[head] = rx_byte;
    received_ms[head] = HAL_GetTick();
    head = next;
  }
  if (IMUUART_StartReceive() != HAL_OK) {
    ++g_imu_rx_errors;
    gap();
  }
}
void IMUUART_ErrorCallback(UART_HandleTypeDef *h)
{
  if (!IMU_ENABLE || h->Instance != USART3)
    return;
  ++g_imu_rx_errors;
  gap();
  if (h->RxState == HAL_UART_STATE_READY && IMUUART_StartReceive() != HAL_OK)
    ++g_imu_rx_errors;
}
void IMU_Init(void)
{
  MS901M_Init(&g_ms901m_parser);
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  gap();
  seen_epoch = epoch;
  __set_PRIMASK(key);
  g_imu_sample = g_ms901m_parser.sample;
  query_reg = 3;
  g_imu_baudrate = IMU_BAUDRATE;
  g_imu_detected_baud = 0;
  g_imu_queries = g_imu_tx_errors = 0;
  g_imu_online = 0;
  g_imu_sample_age_ms = UINT32_MAX;
  last_query = HAL_GetTick() - IMU_RANGE_QUERY_MS;
}
static void query_ranges(uint32_t now)
{
  if (huart3.gState != HAL_UART_STATE_READY) {
    if ((uint32_t)(now - query_started) >= IMU_TX_TIMEOUT_MS) {
      (void)HAL_UART_AbortTransmit_IT(&huart3);
      ++g_imu_tx_errors;
    }
    return;
  }
  uint32_t period = g_ms901m_parser.ranges_valid == 3U ? IMU_RANGE_REFRESH_MS : IMU_RANGE_QUERY_MS;
  if ((uint32_t)(now - last_query) < period)
    return;
  MS901M_ReadRangeCommand(query_reg, query_frame);
  if (HAL_UART_Transmit_IT(&huart3, query_frame, sizeof query_frame) == HAL_OK) {
    query_started = last_query = now;
    ++g_imu_queries;
    query_reg = query_reg == 3 ? 4 : 3;
  } else {
    last_query = now;
    ++g_imu_tx_errors;
  }
}
static uint32_t attitude_age(const MS901MSample *sample, uint32_t now)
{
  uint32_t age = (sample->valid_mask & MS901M_ANGLE) ? now - sample->angle_ms : UINT32_MAX;
  if (sample->valid_mask & MS901M_QUATERNION) {
    uint32_t quat_age = now - sample->quaternion_ms;
    if (quat_age <= IMU_QUAT_MAX_AGE_MS && quat_age < age)
      age = quat_age;
  }
  return age;
}
void IMU_Process(void)
{
  if (!IMU_ENABLE)
    return;
  uint8_t bytes[IMU_RX_CHUNK];
  uint32_t stamps[IMU_RX_CHUNK];
  uint32_t key = __get_PRIMASK();
  uint8_t empty = 0;
  __disable_irq();
  if (huart3.RxState == HAL_UART_STATE_READY && IMUUART_StartReceive() != HAL_OK) {
    ++g_imu_rx_errors;
    gap();
  }
  __set_PRIMASK(key);
  for (unsigned consumed = 0; consumed < IMU_RX_BUDGET;) {
    uint16_t n = 0;
    key = __get_PRIMASK();
    __disable_irq();
    uint32_t current_epoch = epoch;
    while (n < IMU_RX_CHUNK && tail != head) {
      bytes[n] = ring[tail];
      stamps[n++] = received_ms[tail];
      tail = (uint16_t)((tail + 1U) % IMU_RX_CAPACITY);
    }
    empty = (uint8_t)(tail == head);
    __set_PRIMASK(key);
    if (current_epoch != seen_epoch) {
      MS901M_ResetStream(&g_ms901m_parser);
      seen_epoch = current_epoch;
    }
    for (unsigned at = 0; at < n;) {
      unsigned end = at + 1U;
      while (end < n && stamps[end] == stamps[at])
        ++end;
      MS901M_Feed(&g_ms901m_parser, bytes + at, end - at, stamps[at]);
      at = end;
    }
    consumed += n;
    if (empty)
      break;
  }
  uint32_t now = HAL_GetTick();
  /* Poll wall time only after draining the ring, preserving timestamp order
     if the bounded budget leaves older bytes for the next service pass. */
  if (empty)
    MS901M_Poll(&g_ms901m_parser, now);
  key = __get_PRIMASK();
  __disable_irq();
  if (epoch != seen_epoch) {
    MS901M_ResetStream(&g_ms901m_parser);
    seen_epoch = epoch;
  }
  __set_PRIMASK(key);
  if (g_imu_online && attitude_age(&g_ms901m_parser.sample, now) > IMU_STALE_MS)
    MS901M_ResetStream(&g_ms901m_parser);
  query_ranges(now);
  key = __get_PRIMASK();
  __disable_irq();
  /* An RX error can interrupt parsing or range queries. Never publish a
     packet from that interrupted epoch as a valid live sample. */
  if (epoch != seen_epoch) {
    MS901M_ResetStream(&g_ms901m_parser);
    seen_epoch = epoch;
  }
  g_imu_sample = g_ms901m_parser.sample;
  g_imu_sample_age_ms = attitude_age(&g_ms901m_parser.sample, now);
  g_imu_online = (uint8_t)(g_imu_sample_age_ms <= IMU_STALE_MS);
  g_imu_detected_baud = g_imu_online ? IMU_BAUDRATE : 0;
  __set_PRIMASK(key);
}

#include "imu_uart.h"
#include "control_uart.h"
#include "debug_uart.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
UART_HandleTypeDef huart1={USART1,0,HAL_UART_STATE_READY,HAL_UART_STATE_READY};
UART_HandleTypeDef huart2={USART2,0,HAL_UART_STATE_READY,HAL_UART_STATE_READY};
UART_HandleTypeDef huart3={USART3,0,HAL_UART_STATE_READY,HAL_UART_STATE_READY};
uint32_t uart_mock_time,uart_mock_mask,uart_mock_ipsr;
static uint8_t *rx[4];static const uint8_t *tx[4];
static unsigned port_index(UART_HandleTypeDef *h) {return (unsigned)(uintptr_t)h->Instance;}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h,uint8_t *p,uint16_t n)
{assert(n==1);rx[port_index(h)]=p;h->RxState=HAL_UART_STATE_BUSY_RX;h->ErrorCode=0;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h,const uint8_t *p,uint16_t n,uint32_t timeout)
{(void)h;(void)p;(void)n;(void)timeout;assert(0);return HAL_ERROR;}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h,const uint8_t *p,uint16_t n)
{assert(h!=&huart3 && n);tx[port_index(h)]=p;h->gState=HAL_UART_STATE_BUSY_TX;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *h)
{h->gState=HAL_UART_STATE_READY;HAL_UART_AbortTransmitCpltCallback(h);return HAL_OK;}
void SCB_CleanDCache_by_Addr(uint32_t *p,int32_t n){assert(((uintptr_t)p&31U)==0 && n>0 && n<=256 && !(n&31));}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *h,const uint8_t *p,uint16_t n)
{ assert(h==&huart3 && n==6 && p[0]==0x55 && p[1]==0xAF && (p[2]==0x83 || p[2]==0x84));
  tx[3]=p;h->gState=HAL_UART_STATE_BUSY_TX;return HAL_OK; }
static void put(UART_HandleTypeDef *h,uint8_t b)
{assert(rx[port_index(h)]);*rx[port_index(h)]=b;h->RxState=HAL_UART_STATE_READY;HAL_UART_RxCpltCallback(h);}
static void angle(void)
{const uint8_t a[]={0x55,0x55,1,6,0,0,0,0,0,0x40,0xF1};for(unsigned i=0;i<11;++i)put(&huart3,a[i]);}
int main(void)
{
  IMU_Init();assert(IMUUART_StartReceive()==HAL_OK && UART1_StartReceive()==HAL_OK && UART2_StartReceive()==HAL_OK);
  put(&huart1,0xAA);put(&huart2,'$');angle();IMU_Process();
  uint8_t b[3];uint32_t epoch;
  assert(UART1_ReadStream(b,3,&epoch)==1 && b[0]==0xAA);assert(UART2_ReadStream(b,3,&epoch)==1 && b[0]=='$');
  assert(g_imu_sample.angle_seq==1 && g_imu_detected_baud==IMU_BAUDRATE && g_imu_rx_bytes==11);
  puts("IMUUART PASS 01 three-way RX callback dispatch and independent sensor/command/debug rings");
  assert(UART1_SendAsync((uint8_t *)"P",1)==HAL_OK && UART2_SendAsync((uint8_t *)"D",1)==HAL_OK);
  uint32_t version=g_imu_sample.epoch;put(&huart3,0x55);put(&huart3,0x53);IMU_Process();
  huart3.ErrorCode=HAL_UART_ERROR_ORE;huart3.RxState=HAL_UART_STATE_READY;HAL_UART_ErrorCallback(&huart3);IMU_Process();
  assert(!g_imu_sample.valid_mask && g_imu_sample.epoch!=version && g_imu_rx_errors==1);
  assert(g_uart1_tx_active && g_uart2_tx_active && tx[1][0]=='P' && tx[2][0]=='D');
  puts("IMUUART PASS 02 sensor errors invalidate its epoch without aborting either independent DMA TX");
  assert(g_imu_queries==1 && tx[3][2]==0x83);
  uart_mock_time=100;IMU_Process();assert(g_imu_tx_errors==1 && huart3.gState==HAL_UART_STATE_READY);
  IMU_Process();assert(g_imu_queries==2 && tx[3][2]==0x84);
  huart3.gState=HAL_UART_STATE_READY;
  const uint8_t ackg[]={0x55,0xAF,3,1,0,8},acka[]={0x55,0xAF,4,1,0,9};
  for(unsigned i=0;i<6;++i){put(&huart3,ackg[i]);}for(unsigned i=0;i<6;++i){put(&huart3,acka[i]);}
  angle();IMU_Process();assert(g_ms901m_parser.ranges_valid==3 && g_imu_online);
  puts("IMUUART PASS 03 bounded read-only range queries, TX timeout recovery and ACK decode");
  uart_mock_time=200;angle();IMU_Process();
  for(unsigned i=0;i<600;++i) { put(&huart3,1); }
  IMU_Process();assert(g_imu_rx_dropped && !g_uart1_rx_dropped && !g_uart2_rx_dropped);
  angle();IMU_Process();assert(g_imu_sample.valid_mask&MS901M_ANGLE);
  assert(!uart_mock_mask);
  puts("IMUUART PASS 04 sensor overflow resynchronizes; command ports remain independent");
  /* Buffer at reception time, then delay service beyond freshness threshold. */
  uart_mock_time=4010;angle();uart_mock_time=4310;IMU_Process();
  assert(!g_imu_sample.valid_mask && g_imu_sample_age_ms==UINT32_MAX);
  assert(!g_imu_online && !g_imu_detected_baud);
  angle();IMU_Process();assert(g_imu_online && g_imu_sample_age_ms==0 && g_imu_detected_baud==IMU_BAUDRATE);
  puts("IMUUART PASS 05 delayed queued packets stay stale; a fresh packet restores online status");
  uint32_t sequence=g_imu_sample.angle_seq,timeouts=g_ms901m_parser.timeouts;
  const uint8_t a[]={0x55,0x55,1,6,0,0,0,0,0,0x40,0xF1};
  uart_mock_time=4320;for(unsigned i=0;i<5;++i)put(&huart3,a[i]);
  uart_mock_time=4520;for(unsigned i=5;i<11;++i)put(&huart3,a[i]);
  IMU_Process();assert(g_imu_sample.angle_seq==sequence && g_ms901m_parser.timeouts>timeouts);
  angle();IMU_Process();assert(g_imu_online && g_imu_sample.angle_seq==sequence+1U);
  puts("IMUUART PASS 06 a receive-time partial-frame gap cannot be hidden by batched parsing");
  /* More than one service budget: noise then a complete packet at the end. */
  for(unsigned i=0;i<300;++i)put(&huart3,1);
  uart_mock_time=4530;angle();IMU_Process();
  assert(g_imu_sample.angle_seq==sequence+1U);
  IMU_Process();assert(g_imu_sample.angle_seq==sequence+2U && g_imu_sample.angle_ms==4530);
  assert(!uart_mock_mask);
  puts("IMUUART PASS 07 bounded multi-pass draining preserves receive order and packet timestamps");
  const uint8_t quat[]={0x55,0x55,2,8,0xFF,0x7F,0,0,0,0,0,0,0x32};
  uart_mock_time=4530+IMU_STALE_MS+1U;
  version=g_imu_sample.epoch;
  for(unsigned i=0;i<sizeof quat;++i)put(&huart3,quat[i]);
  IMU_Process();assert(g_imu_online && g_imu_sample_age_ms==0 && g_imu_sample.epoch==version);
  uart_mock_time+=IMU_QUAT_MAX_AGE_MS+1U;IMU_Process();
  assert(!g_imu_online && g_imu_sample.epoch!=version);
  puts("IMUUART PASS 08 fresh quaternion alone keeps the link online until it goes stale");
  return 0;
}

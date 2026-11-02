#include "control_uart.h"
#include "debug_uart.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
UART_HandleTypeDef huart1={USART1,0,HAL_UART_STATE_READY,HAL_UART_STATE_READY};
UART_HandleTypeDef huart2={USART2,0,HAL_UART_STATE_READY,HAL_UART_STATE_READY};
uint32_t uart_mock_time,uart_mock_mask,uart_mock_ipsr;
static uint8_t *receive[2];static const uint8_t *transmit[2];
static uint16_t tx_size[2];static unsigned aborts[2];
static unsigned cleaned_span;
static int index_of(UART_HandleTypeDef *h) { assert(h==&huart1 || h==&huart2);return h==&huart2; }
void SCB_CleanDCache_by_Addr(uint32_t *p,int32_t n)
{ assert(((uintptr_t)p&31U)==0 && n>0 && n<=256 && !(n&31) && !uart_mock_mask); cleaned_span=(unsigned)n; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h,uint8_t *p,uint16_t n)
{ assert(n==1);receive[index_of(h)]=p;h->RxState=HAL_UART_STATE_BUSY_RX;h->ErrorCode=0;return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h,const uint8_t *p,uint16_t n,uint32_t t)
{ (void)h;(void)p;(void)n;(void)t;assert(0);return HAL_ERROR; }
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h,const uint8_t *p,uint16_t n)
{ int i=index_of(h);assert(cleaned_span==UART_DMA_CACHE_BYTES(n));transmit[i]=p;tx_size[i]=n;h->gState=HAL_UART_STATE_BUSY_TX;return HAL_OK; }
HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *h)
{ ++aborts[index_of(h)];return HAL_OK; }
static void put(UART_HandleTypeDef *h,uint8_t b)
{ *receive[index_of(h)]=b;h->RxState=HAL_UART_STATE_READY;HAL_UART_RxCpltCallback(h); }
static void complete(UART_HandleTypeDef *h)
{ h->gState=HAL_UART_STATE_READY;HAL_UART_TxCpltCallback(h); }
int main(void)
{
  uint8_t pi[]={0xAA,0x55,0x11,0},debug[]={1,2,3,4,5},out[8];uint32_t epoch1,epoch3;
  assert(UART1_StartReceive()==HAL_OK && UART2_StartReceive()==HAL_OK && receive[0]!=receive[1]);
  assert(UART1_SendAsync(pi,sizeof pi)==HAL_OK && UART2_SendAsync(debug,sizeof debug)==HAL_OK);
  assert(transmit[0]!=transmit[1] && tx_size[0]==4 && tx_size[1]==5);
  memset(pi,0,sizeof pi);memset(debug,0,sizeof debug);
  assert(transmit[0][0]==0xAA && transmit[1][0]==1);
  assert(UART1_SendAsync(debug,5)==HAL_BUSY && UART2_SendAsync(pi,4)==HAL_BUSY);
  complete(&huart2);assert(!g_uart2_tx_active && g_uart1_tx_active && g_uart2_tx_frames==1 && !g_uart1_tx_frames);
  complete(&huart1);assert(g_uart1_tx_frames==1 && g_uart1_tx_bytes==4 && g_uart2_tx_bytes==5);
  puts("DUAL UART PASS 01 separate DMA buffers, busy state, callback dispatch and TX statistics");
  put(&huart1,0xAA);put(&huart2,'$');put(&huart1,0x55);put(&huart2,'V');
  assert(UART1_ReadStream(out,8,&epoch1)==2 && out[0]==0xAA && out[1]==0x55);
  assert(UART2_ReadStream(out,8,&epoch3)==2 && out[0]=='$' && out[1]=='V');
  put(&huart1,1);put(&huart2,2);(void)UART1_DiscardReceive();
  assert(UART1_ReadStream(out,8,&epoch1)==0 && UART2_ReadStream(out,8,&epoch3)==1 && out[0]==2);
  assert(epoch1==1 && epoch3==0);
  puts("DUAL UART PASS 02 separate RX rings and independent discard/continuity epochs");
  put(&huart2,9);huart1.ErrorCode=HAL_UART_ERROR_ORE;huart1.RxState=HAL_UART_STATE_READY;HAL_UART_ErrorCallback(&huart1);
  assert(g_uart1_rx_errors==1 && !g_uart2_rx_errors);
  assert(UART2_ReadStream(out,8,&epoch3)==1 && out[0]==9 && epoch3==0);
  for(unsigned i=0;i<300;++i) put(&huart1,(uint8_t)i);
  assert(g_uart1_rx_dropped && !g_uart2_rx_dropped);
  puts("DUAL UART PASS 03 errors and overflow on one UART do not corrupt the other");
  assert(UART1_SendAsync((uint8_t *)"x",1)==HAL_OK);
  uart_mock_time=50;assert(UART2_SendAsync((uint8_t *)"y",1)==HAL_OK);
  uart_mock_time=100;UART1_Process();UART2_Process();assert(aborts[0]==1 && !aborts[1]);
  assert(UART1_SendAsync((uint8_t *)"z",1)==HAL_BUSY);
  huart1.gState=HAL_UART_STATE_READY;HAL_UART_AbortTransmitCpltCallback(&huart1);
  assert(!g_uart1_tx_active && g_uart2_tx_active);complete(&huart2);
  assert(!uart_mock_mask);
  puts("DUAL UART PASS 04 independent timeout/abort and buffer lifetime until abort completion");
  return 0;
}

#include "control_uart.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static DMA_HandleTypeDef dma = {0, HAL_DMA_STATE_READY, 0};
UART_HandleTypeDef huart1 = {USART1, 0, HAL_UART_STATE_READY, HAL_UART_STATE_READY, &dma};
uint32_t uart_mock_time, uart_mock_mask, uart_mock_ipsr;
static uint8_t *cpu_buffer;
static uint8_t memory[UART1_RX_DMA_CAPACITY];
static uint16_t write_pos;
static unsigned starts, invalidates, aborts, dma_aborts, uart_aborts, inject_error, inject_overwrite;
static HAL_StatusTypeDef start_result = HAL_OK;

static void feed(unsigned count, unsigned first)
{
  assert(dma.state == HAL_DMA_STATE_BUSY);
  for (unsigned i=0; i<count; ++i) {
    memory[write_pos] = (uint8_t)(first+i);
    write_pos = (uint16_t)((write_pos+1U) % UART1_RX_DMA_CAPACITY);
  }
  dma.remaining = UART1_RX_DMA_CAPACITY-write_pos;
}
void SCB_CleanInvalidateDCache_by_Addr(uint32_t *p, int32_t n)
{
  assert(!uart_mock_mask && huart1.RxState == HAL_UART_STATE_READY);
  assert(dma.state == HAL_DMA_STATE_READY);
  assert(!((uintptr_t)p & 31U) && n == UART1_RX_DMA_CAPACITY);
  cpu_buffer = (uint8_t *)p;
}
void SCB_InvalidateDCache_by_Addr(uint32_t *p, int32_t n)
{
  assert(!uart_mock_mask); /* Cache maintenance and memcpy must be preemptible. */
  assert(!((uintptr_t)p & 31U) && n>0 && !(n&31));
  size_t offset = (uint8_t *)p-cpu_buffer;
  assert(offset+(size_t)n <= sizeof memory);
  memcpy(p,memory+offset,(size_t)n); ++invalidates;
  if (inject_error) {
    inject_error=0; huart1.ErrorCode=HAL_UART_ERROR_ORE;
    huart1.RxState=HAL_UART_STATE_READY; dma.state=HAL_DMA_STATE_READY;
    UART1_RxErrorCallback(&huart1);
  }
  if (inject_overwrite) {
    inject_overwrite=0; feed(2048,99); uart_mock_time+=23;
  }
}
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *h, uint8_t *p, uint16_t n)
{
  assert(h==&huart1 && p==cpu_buffer && n==sizeof memory && !uart_mock_mask);
  assert(h->RxState==HAL_UART_STATE_READY && dma.state==HAL_DMA_STATE_READY);
  if (start_result != HAL_OK) return start_result;
  memset(memory,0,sizeof memory); memset(cpu_buffer,0xA5,sizeof memory);
  write_pos=0; dma.remaining=n; dma.interrupts=DMA_IT_HT|DMA_IT_TC;
  dma.state=HAL_DMA_STATE_BUSY; h->RxState=HAL_UART_STATE_BUSY_RX;
  h->ErrorCode=0; ++starts;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *h)
{
  assert(h==&huart1 && dma.state==HAL_DMA_STATE_BUSY && !uart_mock_mask);
  ++aborts; dma.state=HAL_DMA_STATE_ABORT;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_DMA_Abort(DMA_HandleTypeDef *d)
{
  assert(d==&dma && !uart_mock_mask);
  ++dma_aborts; d->state=HAL_DMA_STATE_READY;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *h)
{
  assert(h==&huart1 && !uart_mock_mask);
  ++uart_aborts; h->RxState=HAL_UART_STATE_READY; h->ErrorCode=0;
  return HAL_OK;
}
static uint32_t fresh(void)
{
  huart1.RxState=HAL_UART_STATE_READY; dma.state=HAL_DMA_STATE_READY;
  assert(UART1_StartReceive()==HAL_OK && dma.interrupts==0);
  return UART1_DiscardReceive();
}
static void expect(uint8_t *data, unsigned count, unsigned first)
{ for(unsigned i=0;i<count;++i) assert(data[i]==(uint8_t)(first+i)); }

int main(void)
{
  uint8_t out[1024]; uint32_t epoch, base=fresh();
  assert(UART1_StartReceive()==HAL_BUSY);
  feed(3,0xAA); uart_mock_time+=2;
  assert(UART1_ReadStream(out,sizeof out,&epoch)==3 && epoch==base);
  expect(out,3,0xAA); assert(g_uart1_rx_bytes==3 && invalidates && !uart_mock_mask);
  puts("RX DMA PASS 01 short frames delivered without IDLE/byte interrupts; stale cache replaced");

  feed(10,10); uart_mock_time+=2;
  assert(UART1_ReadStream(NULL,2,&epoch)==0);
  assert(UART1_ReadStream(out,0,&epoch)==0 && epoch==base);
  assert(UART1_Read(out,2)==2); expect(out,2,10);
  assert(UART1_Read(out,8)==8); expect(out,8,12);
  assert(UART1_Read(out,8)==0);
  puts("RX DMA PASS 02 bounded reads preserve unread data; zero capacity and null output are safe");

  base=fresh();
  for(unsigned i=0;i<5;++i) {
    feed(200,200*i); uart_mock_time+=2;
    assert(UART1_ReadStream(out,sizeof out,&epoch)==200 && epoch==base);
    expect(out,200,200*i);
  }
  feed(100,1000); uart_mock_time+=2;
  assert(UART1_ReadStream(out,sizeof out,&epoch)==100 && epoch==base);
  expect(out,100,1000);
  puts("RX DMA PASS 03 physical ring wrap copies two aligned cache ranges in order");

  base=fresh(); unsigned starts_before=starts;
  uint32_t bytes_before=g_uart1_rx_bytes, drops_before=g_uart1_rx_dropped;
  for(unsigned i=0;i<100;++i) {
    feed(184,184*i); uart_mock_time+=2; /* ~921600 baud, continuous 8N1. */
    assert(UART1_ReadStream(out,sizeof out,&epoch)==184 && epoch==base);
    expect(out,184,184*i);
  }
  assert(starts==starts_before && g_uart1_rx_bytes-bytes_before==18400);
  assert(g_uart1_rx_dropped==drops_before && !dma.interrupts);
  puts("RX DMA PASS 04 18400 continuous simulated bytes: no loss, no restart, no HT/TC interrupts");

  base=fresh(); feed(600,0); uart_mock_time+=6;
  assert(UART1_ReadStream(out,32,&epoch)==32 && epoch==base);
  feed(600,600); uart_mock_time+=6;
  assert(UART1_ReadStream(out,sizeof out,&epoch)==0 && epoch!=base);
  feed(4,71); uart_mock_time+=1;
  assert(UART1_Read(out,4)==4); expect(out,4,71);
  puts("RX DMA PASS 05 unread backlog overflow discards the discontinuous stream, then recovers");

  base=fresh(); uint32_t gaps=g_uart1_rx_poll_gaps;
  feed(2048,0); uart_mock_time+=23; /* NDTR aliases its original position. */
  assert(UART1_ReadStream(out,sizeof out,&epoch)==0 && epoch!=base);
  assert(g_uart1_rx_poll_gaps==gaps+1);
  base=fresh(); feed(2,12); uart_mock_time+=UART1_RX_POLL_LIMIT_MS-1U;
  assert(UART1_ReadStream(out,2,&epoch)==2 && epoch==base);
  feed(2,22); uart_mock_time+=UART1_RX_POLL_LIMIT_MS;
  assert(UART1_ReadStream(out,2,&epoch)==0 && epoch!=base);
  puts("RX DMA PASS 06 missed poll and exact deadline reject ambiguous full revolutions");

  uart_mock_time=UINT32_MAX-2U; base=fresh(); feed(6,77); uart_mock_time+=4;
  assert(UART1_ReadStream(out,6,&epoch)==6 && epoch==base); expect(out,6,77);
  feed(20,88); uint32_t discarded=UART1_DiscardReceive();
  assert(discarded!=base && UART1_ReadStream(out,20,&epoch)==0 && epoch==discarded);
  puts("RX DMA PASS 07 HAL tick wrap and explicit STOP discard maintain continuity epochs");

  base=fresh(); feed(5,80); inject_error=1;
  assert(UART1_ReadStream(out,5,&epoch)==0 && epoch!=base);
  assert(UART1_Read(out,5)==0); /* Task restarts the aborted receiver. */
  feed(5,90); uart_mock_time+=1;
  assert(UART1_Read(out,5)==5); expect(out,5,90);
  puts("RX DMA PASS 08 RX error during an unmasked copy rejects all copied bytes and restarts in task");

  base=fresh(); feed(5,50); inject_overwrite=1;
  assert(UART1_ReadStream(out,5,&epoch)==0 && epoch!=base);
  puts("RX DMA PASS 09 DMA overwrite/preemption during copy is detected before publishing data");

  base=fresh(); huart1.ErrorCode=HAL_UART_ERROR_DMA;
  huart1.RxState=HAL_UART_STATE_READY; /* HAL TX error may leave RX DMA running. */
  UART1_RxErrorCallback(&huart1); unsigned old_aborts=dma_aborts;
  assert(UART1_ReadStream(out,5,&epoch)==0 && epoch!=base && dma_aborts==old_aborts+1);
  assert(UART1_Read(out,5)==0 && dma_aborts==old_aborts+1);
  feed(5,32); uart_mock_time+=1;
  assert(UART1_Read(out,5)==5); expect(out,5,32);
  puts("RX DMA PASS 10 a stale enabled stream is aborted before the task re-arms it");

  huart1.RxState=HAL_UART_STATE_READY; dma.state=HAL_DMA_STATE_READY;
  start_result=HAL_ERROR;
  assert(UART1_Read(out,5)==0);
  start_result=HAL_OK;
  assert(UART1_Read(out,5)==0);
  feed(300,0); uart_mock_time+=3;
  assert(UART1_Read(out,sizeof out)==UART1_RX_READ_MAX); expect(out,256,0);
  assert(UART1_Read(out,sizeof out)==44); expect(out,44,256);
  assert(!uart_mock_mask);
  puts("RX DMA PASS 11 receive-start failure retries; per-call work is bounded to 256 bytes");

  /* Field failure 2026-11-01: an overrun made HAL end its transfer (ready
     state) while the circular stream stayed enabled. Receive must recover on
     the next service call instead of spinning on HAL_BUSY forever. */
  base=fresh(); huart1.ErrorCode=HAL_UART_ERROR_ORE;
  huart1.RxState=HAL_UART_STATE_READY;
  UART1_RxErrorCallback(&huart1);
  assert(dma.state==HAL_DMA_STATE_BUSY); /* stream still enabled, as on the board */
  assert(UART1_ReadStream(out,5,&epoch)==0 && epoch!=base);
  assert(dma.state==HAL_DMA_STATE_READY && huart1.RxState==HAL_UART_STATE_READY);
  assert(UART1_Read(out,5)==0); /* service calls re-arm the receiver */
  feed(5,44); uart_mock_time+=1;
  assert(UART1_Read(out,5)==5); expect(out,5,44);
  puts("RX DMA PASS 12 overrun with a stale enabled stream recovers on the next read");

  /* Field failure 2026-11-02: the UART returned to READY without this code
     seeing an error, so rx_faulted stayed 0 while the circular stream was
     still enabled. The re-arm path must clean that stale stream itself. */
  base=fresh(); huart1.ErrorCode=HAL_UART_ERROR_DMA;
  huart1.RxState=HAL_UART_STATE_READY; dma.state=HAL_DMA_STATE_BUSY;
  unsigned old=dma_aborts;
  assert(UART1_ReadStream(out,5,&epoch)==0 && epoch!=base && dma_aborts==old+1);
  /* The same call cleans the stale stream and re-arms it for real. */
  assert(dma.state==HAL_DMA_STATE_BUSY && huart1.RxState==HAL_UART_STATE_BUSY_RX);
  assert(UART1_Read(out,5)==0);
  feed(5,55); uart_mock_time+=1;
  assert(UART1_Read(out,5)==5); expect(out,5,55);
  puts("RX DMA PASS 13 a ready UART with a stale enabled stream re-arms without an error callback");
  puts("ALL RX DMA TESTS PASSED (13 groups)");
  return 0;
}

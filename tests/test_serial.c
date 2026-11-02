#include "vofa.h"
#include "motor_telemetry.h"
#include "motor_driver.h"
#include "motor_tuning_example.h"
#include "chassis_command.h"
#include "chassis_serial.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart2={USART2,0,HAL_UART_STATE_READY,HAL_UART_STATE_READY};
UART_HandleTypeDef huart1={USART1,0,HAL_UART_STATE_READY,HAL_UART_STATE_READY};
uint32_t uart_mock_time, uart_mock_mask, uart_mock_ipsr;
volatile uint32_t g_d24a_voltage_filtered_mv, g_d24a_voltage_last_sample_ms;
volatile uint8_t g_d24a_voltage_valid;
volatile uint32_t g_test_state, g_tuning_state;
volatile ChassisPose g_chassis_pose;
volatile uint8_t g_chassis_csv_enabled;
static const uint8_t *inflight;
static uint8_t *receive;
static uint16_t inflight_size;
static unsigned tx_starts, aborts, rx_starts, snapshots, groups;
static HAL_StatusTypeDef start_result=HAL_OK, snapshot_result;
static HAL_StatusTypeDef rx_start_result=HAL_OK;
static MotorSnapshot feedback;
static uint8_t dma_view[UART2_TX_CAPACITY];
static const uint8_t *cleaned;
static unsigned cache_cleans;
static unsigned cleaned_span;
static int delayed_abort;
void SCB_CleanDCache_by_Addr(uint32_t *p,int32_t n)
{
  assert(((uintptr_t)p & 31U)==0 && n>0 && (uint32_t)n<=UART2_TX_CAPACITY && !(n&31));
  assert(!uart_mock_mask);
  cleaned=(const uint8_t *)p;
  memcpy(dma_view,p,(size_t)n); cleaned_span=(unsigned)n; ++cache_cleans;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h, const uint8_t *p,
                                  uint16_t n, uint32_t timeout)
{ (void)h; (void)p; (void)n; (void)timeout; assert(!"Blocking TX used"); return HAL_ERROR; }
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h,const uint8_t *p,uint16_t n)
{
  assert(h==&huart2 && n && n<=UART2_TX_CAPACITY);
  assert(uart_mock_mask==0); /* Packet copies/start do not hold off control IRQ. */
  if (start_result!=HAL_OK) return start_result;
  assert(h->gState==HAL_UART_STATE_READY);
  assert(p==cleaned && cache_cleans>tx_starts);
  assert(cleaned_span==UART_DMA_CACHE_BYTES(n));
  inflight=dma_view; inflight_size=n; ++tx_starts; h->gState=HAL_UART_STATE_BUSY_TX;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h,uint8_t *p,uint16_t n)
{
  assert(h==&huart2 && n==1); receive=p; ++rx_starts;
  if(rx_start_result==HAL_OK) h->RxState=HAL_UART_STATE_BUSY_RX;
  return rx_start_result;
}
HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *h)
{ assert(h==&huart2); ++aborts;
  if(!delayed_abort) { h->gState=HAL_UART_STATE_READY; HAL_UART_AbortTransmitCpltCallback(h); }
  return HAL_OK; }
MotorResult Motor_GetFeedback(MotorSnapshot *s)
{ ++snapshots; if (snapshot_result!=HAL_OK) return MOTOR_BUSY; *s=feedback; return MOTOR_OK; }
static void complete(void)
{ huart2.gState=HAL_UART_STATE_READY; HAL_UART_TxCpltCallback(&huart2); }
static void pass(const char *s) { printf("SERIAL PASS %02u %s\n",++groups,s); }
static float value(unsigned i)
{
  uint32_t bits=(uint32_t)inflight[4*i] | ((uint32_t)inflight[4*i+1]<<8) |
                ((uint32_t)inflight[4*i+2]<<16) | ((uint32_t)inflight[4*i+3]<<24);
  float x; memcpy(&x,&bits,4); return x;
}

int main(void)
{
  float f[VOFA_MAX_CHANNELS+1U]={1.0f,-2.5f,0.0f,390.0f};
  const uint8_t golden[]={0,0,0x80,0x3F, 0,0,0x20,0xC0,
                         0,0,0,0, 0,0,0xC3,0x43, 0,0,0x80,0x7F};
  assert(Vofa_JustFloat(f,4)==HAL_OK && inflight_size==20);
  assert(memcmp(inflight,golden,sizeof golden)==0);
  assert(g_uart2_tx_frames==0); complete();
  assert(g_uart2_tx_frames==1 && g_uart2_tx_bytes==20);
  pass("reference wire format: little-endian floats, exact footer, completion statistics");

  for (unsigned i=0;i<32;++i) f[i]=(float)i-16.0f;
  assert(Vofa_JustFloat(f,32)==HAL_OK && inflight_size==132);
  uint8_t original[132]; memcpy(original,inflight,132); memset(f,0,sizeof f);
  assert(Vofa_JustFloat(f,4)==HAL_BUSY);
  assert(UART2_Send((uint8_t *)"x",1,1)==HAL_BUSY);
  assert(memcmp(inflight,original,132)==0); complete();
  pass("32 channels fit; copied packet survives caller changes and busy retries");

  for (unsigned i=0;i<36;++i) f[i]=(float)i+.25f;
  assert(Vofa_JustFloat(f,36)==HAL_OK && inflight_size==148);
  assert(memcmp(inflight+144,golden+16,4)==0);
  for (unsigned i=0;i<36;++i) assert(value(i)==f[i]);
  uint8_t extended[148]; memcpy(extended,inflight,148); memset(f,0,sizeof f);
  assert(Vofa_JustFloat(f,36)==HAL_BUSY && memcmp(inflight,extended,148)==0);
  complete();
  pass("36-channel distance frame fits DMA buffer with exact footer and immutable payload");

  unsigned starts=tx_starts;
  assert(Vofa_JustFloat(NULL,1)==HAL_ERROR && Vofa_JustFloat(f,0)==HAL_ERROR);
  assert(Vofa_JustFloat(f,VOFA_MAX_CHANNELS+1U)==HAL_ERROR);
  f[0]=INFINITY; assert(Vofa_JustFloat(f,1)==HAL_ERROR);
  f[0]=NAN; assert(Vofa_JustFloat(f,1)==HAL_ERROR); f[0]=1;
  assert(UART2_SendAsync((uint8_t *)f,257)==HAL_ERROR);
  uart_mock_ipsr=1; assert(Vofa_JustFloat(f,1)==HAL_ERROR);
  assert(Vofa_FireWater("x\n")==HAL_ERROR && UART2_SendAsync((uint8_t *)"x",1)==HAL_ERROR);
  uart_mock_ipsr=0; assert(starts==tx_starts && !g_uart2_tx_active);
  pass("invalid lengths, non-finite values and ISR calls cannot start a transfer");

  assert(Vofa_FireWater("motor:%d,%.1f\n",2,30.0)==HAL_OK);
  assert(inflight_size==13 && memcmp(inflight,"motor:2,30.0\n",13)==0); complete();
  char text[257]; memset(text,'a',256); text[256]=0;
  assert(Vofa_FireWater("%s",text)==HAL_ERROR);
  assert(Vofa_FireWater(NULL)==HAL_ERROR && Vofa_FireWater("")==HAL_ERROR);
  text[255]=0; assert(Vofa_FireWater("%s",text)==HAL_OK && inflight_size==255); complete();
  pass("FireWater formatting and exact capacity boundary reject truncation safely");

  start_result=HAL_ERROR; assert(Vofa_JustFloat(f,1)==HAL_ERROR && !g_uart2_tx_active);
  start_result=HAL_BUSY; assert(Vofa_JustFloat(f,1)==HAL_BUSY && !g_uart2_tx_active);
  start_result=HAL_OK; assert(Vofa_JustFloat(f,1)==HAL_OK);
  UART_HandleTypeDef other={USART3,0,0,0};
  HAL_UART_TxCpltCallback(&other); assert(g_uart2_tx_active); complete();
  pass("HAL start errors release ownership; callbacks from other UARTs are ignored");

  assert(UART2_StartReceive()==HAL_OK);
  uart_mock_time=UINT32_MAX-50U; assert(Vofa_JustFloat(f,1)==HAL_OK);
  uart_mock_time+=99U; UART2_Process(); assert(g_uart2_tx_active && aborts==0);
  uart_mock_time+=1U; uart_mock_mask=1; UART2_Process();
  assert(uart_mock_mask==1 && !g_uart2_tx_active && aborts==1 && g_uart2_tx_timeouts==1);
  uart_mock_mask=0; assert(huart2.RxState==HAL_UART_STATE_BUSY_RX);
  assert(Vofa_JustFloat(f,1)==HAL_OK); complete();
  pass("100 ms TX timeout across tick wrap recovers while preserving RX and PRIMASK");

  assert(Vofa_JustFloat(f,1)==HAL_OK);
  for (unsigned i=0;i<260;++i) {
    *receive=(uint8_t)i; huart2.RxState=HAL_UART_STATE_READY; HAL_UART_RxCpltCallback(&huart2);
  }
  assert(g_uart2_tx_active && g_uart2_rx_bytes==260 && g_uart2_rx_dropped==256);
  uint8_t received[256]; uint32_t epoch;
  uart_mock_mask=1;
  assert(UART2_ReadStream(received,256,&epoch)==4 && epoch==1 && uart_mock_mask==1);
  uart_mock_mask=0;
  for (unsigned i=0;i<4;++i) assert(received[i]==(uint8_t)(i+256));
  huart2.ErrorCode=HAL_UART_ERROR_ORE; huart2.RxState=HAL_UART_STATE_READY;
  unsigned rx_before=rx_starts; HAL_UART_ErrorCallback(&huart2);
  assert(rx_starts==rx_before+1 && g_uart2_rx_errors==1 && g_uart2_tx_active);
  assert(UART2_ReadStream(received,256,&epoch)==0 && epoch==2);
  huart2.ErrorCode=HAL_UART_ERROR_NONE; complete();
  pass("RX overflow flush, coherent continuity epoch, mask restoration and error recovery concurrent with TX");

  feedback.time_ms=1250; feedback.mode=MOTOR_SPEED; feedback.faults=2; feedback.fault_channels=8;
  for (unsigned i=0;i<4;++i) {
    feedback.motor[i].target_rpm=(float)(30+i);
    feedback.motor[i].ramp_rpm=(float)(20+i);
    feedback.motor[i].raw_rpm=(float)(10+i);
    feedback.motor[i].filtered_rpm=(float)(5+i);
    feedback.motor[i].pwm_permille=(int16_t)(-200+(int)i);
    feedback.motor[i].integral=(float)i+.5f;
    feedback.motor[i].target_mps=(float)i+.1f;
    feedback.motor[i].ramp_mps=(float)i+.2f;
    feedback.motor[i].raw_mps=(float)i+.3f;
    feedback.motor[i].filtered_mps=(float)i+.4f;
    feedback.motor[i].pwm_reference_counts=(float)i-3360.0f;
    feedback.motor[i].integral_counts=(float)i+37.0f;
    feedback.motor[i].total_count=(int64_t)22569*(i+1)*(i<2 ? 1 : -1);
  }
  g_d24a_voltage_filtered_mv=12345; g_d24a_voltage_valid=1;
  g_test_state=4; g_tuning_state=2;
  uart_mock_time=2000; g_d24a_voltage_last_sample_ms=2000;
  assert(g_telemetry_units==1 && g_telemetry_motion_enabled==1 && g_telemetry_pose_enabled==1);
  MotorTelemetry_Init(); uart_mock_time+=19; MotorTelemetry_Process();
  assert(g_telemetry_frames==0 && snapshots==0);
  ++uart_mock_time; MotorTelemetry_Process();
  assert(inflight_size==168 && snapshots==1 && value(0)==1.25f && value(40)==0);
  g_telemetry_pose_enabled=0; /* Remaining legacy position regressions use 36 slots. */
  for (unsigned i=0;i<4;++i) {
    unsigned at=1+6*i;
    assert(value(at)==feedback.motor[i].target_mps && value(at+1)==feedback.motor[i].ramp_mps);
    assert(value(at+2)==feedback.motor[i].raw_mps && value(at+3)==feedback.motor[i].filtered_mps);
    assert(value(at+4)==feedback.motor[i].pwm_reference_counts && value(at+5)==feedback.motor[i].integral_counts);
    assert(fabsf(value(32+i)-MOTOR_WHEEL_PERIMETER_M*(float)(i+1)*(i<2 ? 1 : -1))<.000001f);
  }
  assert(value(25)==2 && value(26)==8 && value(27)==1);
  assert(fabsf(value(28)-12.345f)<.0001f && value(29)==1 && value(30)==4 && value(31)==2);
  uart_mock_time+=20; MotorTelemetry_Process(); assert(g_telemetry_dropped==1);
  complete(); uart_mock_time+=20; MotorTelemetry_Process(); complete();
  assert(g_telemetry_frames==2);
  pass("50 Hz, coherent four-axis mapping, voltage/status channels and busy-drop recovery");

  uart_mock_time+=1000; MotorTelemetry_Process();
  assert(value(28)==0 && value(29)==0 && g_telemetry_frames==3); complete();
  MotorTelemetry_Process(); assert(g_telemetry_frames==3); /* No catch-up burst. */
  g_telemetry_enabled=0; uart_mock_time+=20; MotorTelemetry_Process();
  assert(g_telemetry_frames==3);
  g_telemetry_enabled=1; snapshot_result=HAL_BUSY; uart_mock_time+=20; MotorTelemetry_Process();
  assert(g_telemetry_errors==1 && !g_uart2_tx_active); snapshot_result=HAL_OK;
  uart_mock_time=UINT32_MAX-10U; MotorTelemetry_Init(); uart_mock_time+=20;
  g_d24a_voltage_last_sample_ms=uart_mock_time; MotorTelemetry_Process();
  assert(g_telemetry_frames==4 && value(29)==1); complete();
  pass("stale voltage validity, disabled stream, unavailable feedback and scheduler tick wrap");
  g_telemetry_units=0; uart_mock_time+=20; MotorTelemetry_Process();
  for (unsigned i=0;i<4;++i) {
    unsigned at=1+6*i;
    assert(value(at)==feedback.motor[i].target_rpm && value(at+1)==feedback.motor[i].ramp_rpm);
    assert(value(at+2)==feedback.motor[i].raw_rpm && value(at+3)==feedback.motor[i].filtered_rpm);
    assert(value(at+4)==feedback.motor[i].pwm_permille && value(at+5)==feedback.motor[i].integral);
    assert(fabsf(value(32+i)-MOTOR_WHEEL_PERIMETER_M*(float)(i+1)*(i<2 ? 1 : -1))<.000001f);
  }
  complete(); g_telemetry_units=1;
  pass("native and RPM/permille mappings preserve the original 32 slots; appended distance stays metres");

  /* Stopped wheels can coast or be pushed: positions follow counts, not RPM,
     targets, or the idle mode. Exercise signed counts past int32 range. */
  feedback.mode=MOTOR_IDLE;
  memset(feedback.motor,0,sizeof feedback.motor);
  const int64_t counts[4]={(int64_t)INT32_MAX+22569, -(int64_t)INT32_MAX-22569,
                          22569*10+1, -22569*10-1};
  for (unsigned i=0;i<4;++i) feedback.motor[i].total_count=counts[i];
  uart_mock_time+=20; MotorTelemetry_Process();
  assert(inflight_size==148 && value(27)==MOTOR_IDLE);
  for (unsigned i=0;i<4;++i) {
    float expected=(float)((double)counts[i]*(double)MOTOR_WHEEL_PERIMETER_M/22569.0);
    assert(value(32+i)==expected && value(1+6*i)==0 && value(5+6*i)==0);
  }
  float before=value(34); complete();
  feedback.motor[2].total_count+=1;
  uart_mock_time+=20; MotorTelemetry_Process();
  assert(value(34)>before);
  assert(fabsf(value(34)-before-MOTOR_WHEEL_PERIMETER_M/22569.0f)<.0000003f);
  complete();
  pass("signed 64-bit counts, idle/coasting distance and single-count resolution at calibration distances");

  g_telemetry_motion_enabled=0;
  uart_mock_time+=20; MotorTelemetry_Process();
  assert(inflight_size==132 && memcmp(inflight+128,golden+16,4)==0);
  assert(value(25)==feedback.faults && value(31)==g_tuning_state); complete();
  g_telemetry_motion_enabled=1;
  uart_mock_time+=20; MotorTelemetry_Process();
  assert(inflight_size==148 && value(32)>0 && value(33)<0); complete();
  pass("optional legacy 32-channel recording and return to 36 channels preserve status layout");
  g_telemetry_pose_enabled=1;
  g_chassis_pose=(ChassisPose){1.234,-.567,.3,feedback.time_ms,1};
  uart_mock_time+=20; MotorTelemetry_Process();
  assert(inflight_size==168 && memcmp(inflight+164,golden+16,4)==0);
  assert(value(36)==(float)1.234 && value(37)==(float)-.567 && value(38)==(float).3);
  assert(value(39)==(float)feedback.time_ms/1000.0f && value(40)==1); complete();
  g_chassis_pose.time_ms=feedback.time_ms-101U;
  uart_mock_time+=20; MotorTelemetry_Process(); assert(value(40)==0); complete();
  g_chassis_pose.time_ms=feedback.time_ms+1U;
  uart_mock_time+=20; MotorTelemetry_Process(); assert(value(40)==0); complete();
  g_telemetry_motion_enabled=0;
  uart_mock_time+=20; MotorTelemetry_Process(); assert(inflight_size==132); complete();
  g_telemetry_motion_enabled=1; g_telemetry_pose_enabled=0;
  pass("41-channel pose/timestamp/validity, stale or future pose rejected; 32/36 compatibility maintained");
  delayed_abort=1;
  assert(Vofa_JustFloat(f,4)==HAL_OK);
  uint32_t old_timeouts=g_uart2_tx_timeouts, old_frames=g_uart2_tx_frames;
  uart_mock_time+=100; UART2_Process();
  assert(g_uart2_tx_active && g_uart2_tx_timeouts==old_timeouts+1);
  assert(Vofa_JustFloat(f,4)==HAL_BUSY);
  HAL_UART_TxCpltCallback(&huart2);
  assert(g_uart2_tx_active && g_uart2_tx_frames==old_frames);
  UART2_Process(); assert(g_uart2_tx_timeouts==old_timeouts+1);
  huart2.gState=HAL_UART_STATE_READY;
  HAL_UART_AbortTransmitCpltCallback(&huart2);
  assert(!g_uart2_tx_active && UART2_StartReceive()==HAL_OK);
  delayed_abort=0;
  pass("DMA abort is asynchronous: copied buffer stays owned, stale completion ignored, RX remains armed");
  assert(Vofa_JustFloat(f,4)==HAL_OK);
  uint32_t old_errors=g_uart2_tx_errors;
  huart2.gState=HAL_UART_STATE_READY; huart2.ErrorCode=HAL_UART_ERROR_DMA;
  HAL_UART_ErrorCallback(&huart2);
  assert(!g_uart2_tx_active && g_uart2_tx_errors==old_errors+1);
  huart2.ErrorCode=0;
  assert(Vofa_JustFloat(f,4)==HAL_OK); complete();
  pass("DMA transfer error releases packet, records TX error and permits next send");
  uint32_t old_epoch=g_uart2_rx_gap_epoch;
  *receive='X'; huart2.RxState=HAL_UART_STATE_READY; HAL_UART_RxCpltCallback(&huart2);
  uart_mock_mask=1;
  assert(UART2_DiscardReceive()==old_epoch+1 && uart_mock_mask==1);
  assert(UART2_ReadStream(received,sizeof received,&epoch)==0 && epoch==old_epoch+1);
  uart_mock_mask=0;
  rx_start_result=HAL_BUSY;
  *receive='$'; huart2.RxState=HAL_UART_STATE_READY; HAL_UART_RxCpltCallback(&huart2);
  assert(huart2.RxState==HAL_UART_STATE_READY);
  assert(UART2_ReadStream(received,sizeof received,&epoch)==0);
  rx_start_result=HAL_OK;
  assert(UART2_ReadStream(received,sizeof received,&epoch)==0 && huart2.RxState==HAL_UART_STATE_BUSY_RX);
  *receive='V'; huart2.RxState=HAL_UART_STATE_READY; HAL_UART_RxCpltCallback(&huart2);
  assert(UART2_ReadStream(received,sizeof received,&epoch)==1 && received[0]=='V');
  pass("stop flush preserves interrupt mask; failed RX rearm discards bytes and service retries recover reception");
  g_telemetry_enabled=0; memset(&feedback,0,sizeof feedback); feedback.time_ms=2000;
  ++g_autodebug_report_request_seq;
  start_result=HAL_BUSY; uart_mock_time+=20; MotorTelemetry_Process();
  assert(g_autodebug_report_ack_seq!=g_autodebug_report_request_seq);
  start_result=HAL_OK; uart_mock_time+=20; MotorTelemetry_Process();
  assert(g_autodebug_report_ack_seq==g_autodebug_report_request_seq && !g_autodebug_report_result);
  assert(inflight_size>20 && memcmp(inflight,"\r\n[ALL TESTS PASSED]",20)==0); complete();
  starts=tx_starts; uart_mock_time+=20; MotorTelemetry_Process(); assert(tx_starts==starts);
  feedback.motor[1].target_rpm=30;
  ++g_autodebug_report_request_seq; uart_mock_time+=20; MotorTelemetry_Process();
  assert(g_autodebug_report_result==1 && g_autodebug_report_ack_seq==g_autodebug_report_request_seq);
  assert(memcmp(inflight,"\r\n[TEST FAILED]",15)==0); complete();
  pass("opt-in AutoDebug report: idle checks, DMA-busy retry, one-shot acknowledgement and active-target rejection");
  printf("ALL %u SERIAL TEST GROUPS PASSED\n",groups);
  return 0;
}

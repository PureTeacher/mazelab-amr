#include "lidar.h"
#include "board.h"
#include "roboConifg.h"
#include "debug_report.h"
#include "dma_guard.h"
#include "rt_app.h"
#include <string.h>
LidarParser g_lidar;
volatile LidarLinkDiagnostics g_lidar_link_diag;
static uint8_t dma_rx[LIDAR_DMA_SIZE],scratch[LIDAR_HALF_SIZE],command[2],health[10];
static volatile uint32_t epoch,event_half,event_us,rx_done,error_pending;
static uint32_t consumed,deadline,stream_start,parse_offset,parse_stamp,parse_sum;
static uint32_t parser_progress_ms,previous_points;
static volatile uint8_t state;
static volatile uint32_t last_event_us;
static uint8_t retries,scratch_ready,stream_ready;
enum {POWER_WAIT,STOP_SEND,STOP_WAIT,HEALTH_SEND,HEALTH_WAIT,SCAN_SEND,STREAM,RECOVER_WAIT,FAULT};
static int Due(uint32_t now,uint32_t then) {return (int32_t)(now-then)>=0;}
static int Send(uint8_t code) {
 if(huart1.gState!=HAL_UART_STATE_READY) return 0;
 command[0]=0xa5;command[1]=code;
 return HAL_UART_Transmit_IT(&huart1,command,2)==HAL_OK;
}
static void RecordHealth(uint32_t now) {
 g_lidar_link_diag.health_finish_ms=now;
 g_lidar_link_diag.health_tx_complete=(huart1.gState==HAL_UART_STATE_READY);
 g_lidar_link_diag.health_rx_bytes=sizeof(health)-huart1.RxXferCount;
}
static void Failure(LidarFaultReason reason) {
 uint32_t key=__get_PRIMASK();__disable_irq();
 if(state==HEALTH_WAIT)RecordHealth(HAL_GetTick());
 g_lidar_link_diag.failure_state=state;
 g_lidar_link_diag.fault_reason=reason;
 error_pending=0;scratch_ready=0;consumed=epoch;
 __set_PRIMASK(key);
 (void)HAL_UART_Abort(&huart1);Lidar_ResetStream(&g_lidar);
 g_diag.lidar_faults++;g_diag.error_flags|=1U;
 if(++retries>APP_LIDAR_AUTO_RETRIES) {
  state=FAULT;
  (void)Send(0x25); /* Best-effort scan stop, not a power/motor isolation. */
  return;
 }
 state=RECOVER_WAIT;deadline=HAL_GetTick()+250U*retries;
}
void LidarLink_Init(void) {
 Lidar_Init(&g_lidar);epoch=consumed=0;event_half=event_us=0;
 rx_done=error_pending=0;last_event_us=0;scratch_ready=0;retries=0;
 g_lidar_link_diag=(LidarLinkDiagnostics){0};
 state=POWER_WAIT;deadline=HAL_GetTick()+APP_LIDAR_POWER_WAIT_MS;
}
uint32_t LidarLink_State(void) {return state;}
void LidarLink_Retry(void) {
 if(state==FAULT) {retries=0;state=RECOVER_WAIT;deadline=HAL_GetTick();}
}
void LidarLink_HalfISR(uint32_t half) {
 uint32_t now=Board_Micros(),dt=now-last_event_us;
 if(state!=STREAM && state!=SCAN_SEND) return;
 if(epoch) {
  if(dt<g_diag.lidar_half_min_us) g_diag.lidar_half_min_us=dt;
  if(dt>g_diag.lidar_half_max_us) g_diag.lidar_half_max_us=dt;
 }
 last_event_us=now;event_half=half;event_us=now;__DMB();epoch++;
 RT_LidarISR(epoch,now,half);
 if(half==0) g_diag.lidar_ht++;else g_diag.lidar_tc++;
 g_diag.lidar_bytes+=LIDAR_HALF_SIZE;
}
void LidarLink_RxISR(void) {
 if(state==STREAM || state==SCAN_SEND)LidarLink_HalfISR(1U);else rx_done=1;
}
void LidarLink_ErrorISR(void) {error_pending=1;}
static void StreamGap(void) {
 if(g_lidar.waiting_descriptor) Failure(LIDAR_FAULT_STREAM_GAP);else Lidar_ResetStream(&g_lidar);
}
static void Consume(void) {
 uint32_t e,h,t,ndtr,start,finish,amount;LidarBlock block;
 if(!scratch_ready && RT_LidarGet(&block)) {
  e=block.sequence;h=block.half;t=block.stamp_us;
  if(e!=epoch || h>1U || block.length!=LIDAR_HALF_SIZE){g_diag.lidar_overwrite++;StreamGap();return;}
  if(e-consumed>1U) {g_diag.lidar_overwrite+=e-consumed-1U;StreamGap();if(state!=STREAM)return;}
  start=Board_Micros();ndtr=__HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
  if(!DmaGuard_Safe(h,ndtr,start-t)) {
   g_diag.lidar_overwrite++;g_diag.lidar_ambiguous++;consumed=e;StreamGap();return;
  }
  memcpy(scratch,dma_rx+h*LIDAR_HALF_SIZE,LIDAR_HALF_SIZE);__DMB();finish=Board_Micros();
  if(finish-start>g_diag.lidar_copy_max_us)g_diag.lidar_copy_max_us=finish-start;
  consumed=e;
  if(!DmaGuard_Unchanged(e,epoch,h,__HAL_DMA_GET_COUNTER(&hdma_usart1_rx),finish-t)) {
   g_diag.lidar_overwrite++;StreamGap();return;
  }
  parse_offset=0;parse_stamp=t;parse_sum=finish-start;scratch_ready=1;
 }
 if(scratch_ready) {
  start=Board_Micros();amount=LIDAR_HALF_SIZE-parse_offset;if(amount>64U)amount=64U;
  Lidar_Feed(&g_lidar,scratch+parse_offset,amount,parse_stamp);parse_offset+=amount;
  parse_sum+=Board_Micros()-start;
  if(parse_offset==LIDAR_HALF_SIZE) {scratch_ready=0;if(parse_sum>g_diag.lidar_parse_max_us)g_diag.lidar_parse_max_us=parse_sum;}
 }
}
void LidarLink_Service(void) {
 uint32_t now=HAL_GetTick();g_diag.lidar_state=state;
 if(error_pending && state!=FAULT) {Failure(LIDAR_FAULT_UART);return;}
 switch(state) {
 case POWER_WAIT: if(Due(now,deadline)) state=STOP_SEND;break;
 case STOP_SEND:
  if(Send(0x25)) {deadline=now+APP_LIDAR_STOP_WAIT_MS;state=STOP_WAIT;} else Failure(LIDAR_FAULT_TX_START);break;
 case STOP_WAIT: if(Due(now,deadline))state=HEALTH_SEND;break;
 case HEALTH_SEND:
  __HAL_UART_CLEAR_OREFLAG(&huart1);rx_done=0;memset(health,0,sizeof(health));
  if(HAL_UART_Receive_IT(&huart1,health,sizeof(health))!=HAL_OK) {Failure(LIDAR_FAULT_RX_START);break;}
  if(!Send(0x52)) {Failure(LIDAR_FAULT_TX_START);break;}
  g_lidar_link_diag.health_request_ms=now;
  deadline=now+APP_LIDAR_HEALTH_TIMEOUT_MS;state=HEALTH_WAIT;break;
 case HEALTH_WAIT:
  if(rx_done) {
   if(memcmp(health,"\xa5\x5a\x03\x00\x00\x00\x06",7)!=0 || health[7]>2U) {Failure(LIDAR_FAULT_HEALTH_FRAME);break;}
   g_diag.lidar_health=health[7]|((uint32_t)health[8]<<8)|((uint32_t)health[9]<<16);
   if(health[7]==2U) {Failure(LIDAR_FAULT_HEALTH_STATUS);break;}
   RecordHealth(now);
   state=SCAN_SEND;
  } else if(Due(now,deadline))Failure(LIDAR_FAULT_HEALTH_TIMEOUT);break;
 case SCAN_SEND:
  epoch=consumed=0;last_event_us=Board_Micros();scratch_ready=0;Lidar_BeginScan(&g_lidar);
  if(HAL_UART_Receive_DMA(&huart1,dma_rx,sizeof(dma_rx))!=HAL_OK) {Failure(LIDAR_FAULT_RX_START);break;}
  if(!Send(0x20)) {Failure(LIDAR_FAULT_TX_START);break;}
  stream_start=parser_progress_ms=now;previous_points=g_lidar.raw_points;stream_ready=0;state=STREAM;break;
 case STREAM:
  Consume();
  if(state!=STREAM)break;
  if(g_lidar.raw_points!=previous_points){previous_points=g_lidar.raw_points;parser_progress_ms=now;stream_ready=1;}
  /* The descriptor precedes motor stabilization. A 1024-byte DMA half may
     not arrive during startup; keep the short timeout for a running scan. */
  if(!stream_ready) {
   if(now-stream_start>=APP_LIDAR_STARTUP_MS)Failure(LIDAR_FAULT_SCAN_START_TIMEOUT);
   break;
  }
  if((int32_t)(Board_Micros()-last_event_us)>(int32_t)APP_LIDAR_RX_TIMEOUT_US ||
     now-parser_progress_ms>1500U ||
     (now-stream_start>1500U && g_lidar.waiting_descriptor))Failure(LIDAR_FAULT_STREAM_TIMEOUT);
  else if(now-stream_start>3000U) {g_diag.error_flags&=~1U;}
  break;
 case RECOVER_WAIT:
  if(Due(now,deadline)) {
   g_diag.lidar_restarts++;g_lidar_link_diag=(LidarLinkDiagnostics){0};
   if(Board_UART1_Reinit()==HAL_OK)state=STOP_SEND;else Failure(LIDAR_FAULT_REINIT);
  }
  break;
 default:break;
 }
}

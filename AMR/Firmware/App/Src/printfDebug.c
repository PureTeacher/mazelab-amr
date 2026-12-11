#include "printfDebug.h"
#include "board.h"
#include "bt_protocol.h"
#include "debug_report.h"
#include "lidar.h"
#include "MPU6500.h"
#include "rt_app.h"
#include "maze_run.h"
#include "nav_runtime.h"
#include "motor_bench.h"
#include "speed_bench.h"
#include "encoder_telemetry.h"
#include "telemetry_schedule.h"
#include "boot_record.h"
#include "control_trace.h"
#include <string.h>
typedef struct { uint8_t data[800];uint16_t size;uint8_t state; } TxSlot;
enum {FREE,READY,IN_FLIGHT};
static TxSlot tx[2];
static uint8_t rx_byte,rx_ring[256],write_slot,read_slot,queued,retries,fault;
static volatile uint16_t rx_head,rx_tail;
static volatile uint8_t tx_done,rx_lost,error_pending;
static volatile uint32_t last_rx_ms;
static uint16_t sequence;
static uint32_t active_since,last_scan,last_imu,last_encoder,last_status,scan_generation,observed_generation;
static uint32_t last_boot,last_control;
static uint32_t recover_at,session,ack_ms;
static uint8_t have_ack,recovering,warming;
static uint32_t boot_ms;
static ProtocolParser decoder;
static uint8_t payload[PROTO_MAX_PAYLOAD];
static int Due(uint32_t now,uint32_t then) {return (int32_t)(now-then)>=0;}
/* RX/TX services hold the snapshot mutex. Communication loss revokes only
   unconsumed ARM. Accepted autonomous paths own their local fixed lease;
   neither reconnecting nor recovering UART changes epoch/pose/Q_Path. */
static void RevokeLink(void) {
 have_ack=0;g_diag.bt_link_ok=0;g_diag.error_flags|=4U;
 NavRuntime_RevokeArm();
 if(!Maze_Busy() && !g_nav.active && (g_motor.active || g_speed.active ||
    g_motor_request.commit || g_speed_request.commit)) {
  NavCommand stop={0,NAV_STOP,0,0};RT_Submit(&stop);
 }
}
static void Receive(const ProtocolFrame *f,void *unused) {
 (void)unused;
 if(f->type==MSG_HELLO && f->length==4U) {
  uint32_t incoming=Get32(f->payload);
  if(incoming!=session) {
   RevokeLink();
   session=incoming;g_diag.session=session;
  }
  /* Same-session HELLO is an idempotent status retry, not an ACK refresh. */
  last_status=last_boot=HAL_GetTick()-1000U;
 } else if(f->type==0x87 && f->length==8) {
  if(!Maze_Start(f->payload+4,Get32(f->payload)))g_diag.bt_bad_command++;
 } else if(Maze_Busy() && f->type!=MSG_ACK) {
  if(f->type==0x85 && f->length==4 && !memcmp(f->payload,"STOP",4))Maze_Stop(16);
  else g_diag.bt_bad_command++;
 } else if(f->type==MSG_ARM_NAV && f->length==24U) {
  NavPose origin={0.0f,0.0f,1.5707963268f};
  if(Get32(f->payload)!=1U || !session || Get32(f->payload+4)!=session ||
     Get32(f->payload+8)!=g_boot.boot_seq || Get32(f->payload+12)!=g_rt.epoch ||
     Get32(f->payload+20)!=30000U || !have_ack || HAL_GetTick()-ack_ms>=APP_BT_ACK_TIMEOUT_MS ||
     !RT_ArmNavigation(Get32(f->payload+12),&origin,Get32(f->payload+16)))g_diag.bt_bad_command++;
 } else if(f->type==MSG_ACK && f->length==12U && session!=0U) {
  ack_ms=HAL_GetTick();have_ack=1;g_diag.bt_last_ack_ms=ack_ms;
  g_diag.bt_pc_last_seq=Get32(f->payload);g_diag.bt_pc_frames=Get32(f->payload+4);
  g_diag.bt_pc_crc=Get32(f->payload+8);retries=0;
 } else if(f->type==MSG_ZERO && f->length==0U) RT_ImuCommand(1);
 else if(f->type==MSG_CALIBRATE && f->length==0U) RT_ImuCommand(2);
 else if(f->type==MSG_RETRY && f->length==0U) {RT_ImuCommand(3);LidarLink_Retry();}
 else if(f->type==0x85U && f->length>0U && f->length<64U) {
  char line[64];NavCommand command;memcpy(line,f->payload,f->length);line[f->length]=0;
  if(memchr(line,0,f->length)==0 && Nav_Parse(line,&command))RT_Submit(&command);else g_diag.bt_bad_command++;
 }
 else g_diag.bt_bad_command++;
}
static int Enqueue(uint8_t type,uint32_t stamp,uint16_t size) {
 TxSlot *s=&tx[write_slot];
 if(queued==2U || s->state!=FREE)return 0;
 s->size=Protocol_Encode(s->data,type,sequence,stamp,(uint16_t)g_diag.error_flags,payload,size);
 if(!s->size)return 0;
 sequence++;s->state=READY;write_slot^=1U;queued++;
 if(queued>g_diag.tx_queue_peak)g_diag.tx_queue_peak=queued;
 return 1;
}
void Bluetooth_Init(void) {
 boot_ms=HAL_GetTick();warming=1;
 memset(tx,0,sizeof(tx));rx_head=rx_tail=0;rx_lost=tx_done=error_pending=0;
 write_slot=read_slot=queued=retries=fault=recovering=0;sequence=0;session=0;have_ack=0;
 g_diag.bt_link_ok=0;g_diag.session=0;
 last_scan=last_imu=last_encoder=last_control=0;last_status=last_boot=HAL_GetTick()-1000U;scan_generation=observed_generation=0;
 Protocol_Init(&decoder);
 if(HAL_UART_Receive_IT(&huart3,&rx_byte,1)!=HAL_OK)error_pending=1;
 RT_BluetoothISR();
}
void Bluetooth_RxISR(void) {
 uint16_t next=(uint16_t)((rx_head+1U)&255U);
 if(next==rx_tail) {rx_lost=1;g_diag.bt_rx_overflow++;}
 else {rx_ring[rx_head]=rx_byte;__DMB();rx_head=next;}
 g_diag.bt_rx_bytes++;last_rx_ms=HAL_GetTick();
 RT_BluetoothISR();
 if(HAL_UART_Receive_IT(&huart3,&rx_byte,1)!=HAL_OK)error_pending=1;
}
void Bluetooth_TxISR(void) {tx_done=1;RT_TxISR();}
void Bluetooth_ErrorISR(void) {error_pending=1;}
void Bluetooth_Retry(void) {if(fault){fault=0;retries=0;recovering=1;recover_at=HAL_GetTick();}}
static void Fail(void) {
 uint8_t i;
 RevokeLink();
 error_pending=0;g_diag.bt_tx_error++;g_diag.bt_queue_drop+=queued;
 (void)HAL_UART_Abort(&huart3);
 for(i=0;i<2;i++)tx[i].state=FREE;
 queued=write_slot=read_slot=0;tx_done=0;have_ack=0;session=0;g_diag.session=0;
 rx_tail=rx_head;decoder.used=0;
 if(retries<5U)retries++;
 if(retries>=5U && !fault){fault=1;g_diag.bt_faults++;}
 /* Keep RX recovery alive after repeated errors. Only USART3 is retried;
    attempts are bounded to 0.5 Hz after the short initial backoff. */
 recovering=1;recover_at=HAL_GetTick()+(retries>=5U?2000U:250U*retries);
}
static void PackStatus(uint32_t now) {
 const IMU_DriverCounters *s=IMU_DriverStats();
 uint32_t values[16];uint8_t i;
 values[0]=APP_FW_VERSION;values[1]=session;values[2]=now;values[3]=g_diag.lidar_bytes;
 values[4]=g_diag.lidar_ht;values[5]=g_diag.lidar_tc;values[6]=g_diag.lidar_overwrite;
 values[7]=g_lidar.resync_bytes;values[8]=s->completed;values[9]=s->fresh;
 values[10]=s->errors;values[11]=g_diag.bt_uart_done;values[12]=g_diag.bt_tx_bytes;
 values[13]=g_diag.bt_tx_error;values[14]=g_diag.scan_coalesced;values[15]=g_diag.error_flags;
 for(i=0;i<16;i++)Put32(payload+4U*i,values[i]);
}
static void PackEncoder(void) {
 EncoderTelemetry e;uint32_t mask=__get_PRIMASK();
 /* Called with app_mutex held. Brief IRQ masking also makes motor guard state
    and GPIO/timer reads coherent. No transfer, logging or RTOS call here. */
 __disable_irq();
 e.session=session;e.fw_version=APP_FW_VERSION;e.samples=g_rt.encoder_samples;
 e.left_total=(int32_t)g_rt.encoder_left_total;e.right_total=(int32_t)g_rt.encoder_right_total;
 e.left_delta=g_rt.encoder_left_delta;e.right_delta=g_rt.encoder_right_delta;
 e.motor_active=g_motor.active;e.outputs_idle=MotorBench_OutputsIdle();
 e.nav_inhibited=g_rt.nav_inhibited;e.stops=g_rt.stops;e.epoch=g_rt.epoch;
 e.uid0=HAL_GetUIDw0();e.uid1=HAL_GetUIDw1();e.uid2=HAL_GetUIDw2();
 __set_PRIMASK(mask);
 (void)EncoderTelemetry_Pack(payload,sizeof(payload),&e);
}
static void PackBoot(void) {
 uint32_t v[12]={1U,session,APP_FW_VERSION,g_boot.uid0,g_boot.uid1,g_boot.uid2,
  g_boot.boot_seq,g_boot.retained_valid,g_boot.raw_rcc_csr,g_boot.previous_fatal,
  g_boot.startup_outputs_idle,g_boot.build_id};unsigned i;
 for(i=0;i<12U;i++)Put32(payload+4U*i,v[i]);
}
static void PackControl(void) {
 ControlTelemetry v=g_control_snapshot;unsigned i;uint32_t word;
 v.session=session;
 for(i=0;i<sizeof(v)/4U;i++){
  memcpy(&word,((const uint8_t *)&v)+4U*i,4U);Put32(payload+4U*i,word);
 }
}
void Bluetooth_RxService(void) {
 uint32_t now=HAL_GetTick();uint16_t budget=256;
 if(rx_lost){rx_tail=rx_head;decoder.used=0;rx_lost=0;RevokeLink();}
 while(rx_tail!=rx_head && budget--) {
  uint8_t b=rx_ring[rx_tail];rx_tail=(uint16_t)((rx_tail+1U)&255U);
  Protocol_Feed(&decoder,&b,1,Receive,0);
 }
 if(decoder.used && (int32_t)(now-last_rx_ms)>250){decoder.used=0;decoder.format_errors++;}
 g_diag.bt_rx_crc=decoder.crc_errors;g_diag.bt_rx_format=decoder.format_errors;
}
void Bluetooth_Service(void) {
 uint32_t now=HAL_GetTick(),us=Board_Micros(),age;uint16_t i;
 const IMU_Math *imu=IMU_DriverSnapshot();const ScanSnapshot *scan=&g_lidar.latest;
 if(warming) {
  if(now-boot_ms<APP_BT_STARTUP_MS)return;
  warming=0;last_scan=last_imu=last_encoder=last_control=now;
 }
 if(error_pending && !fault && !recovering)Fail();
 if(recovering) {
  if(Due(now,recover_at)) {
   g_diag.bt_restarts++;
   if(Board_UART3_Reinit()==HAL_OK && HAL_UART_Receive_IT(&huart3,&rx_byte,1)==HAL_OK) {
    recovering=0;fault=0;error_pending=0;last_status=last_boot=now-1000U;
   } else {recovering=0;Fail();}
  }return;
 }
 g_diag.bt_link_ok=have_ack && now-ack_ms<APP_BT_ACK_TIMEOUT_MS;
 if(g_diag.bt_link_ok)g_diag.error_flags&=~4U;
 else g_diag.error_flags|=4U;
 if(tx_done) {
  tx_done=0;
  if(queued && tx[read_slot].state==IN_FLIGHT) {
   g_diag.bt_uart_done++;g_diag.bt_tx_bytes+=tx[read_slot].size;
   tx[read_slot].state=FREE;read_slot^=1U;queued--;
  }
 }
 if(queued && tx[read_slot].state==IN_FLIGHT && now-active_since>APP_BT_TX_TIMEOUT_MS){g_diag.bt_tx_timeout++;Fail();return;}
 /* Count only superseded, not-yet-committed complete scans as intentional coalescing. */
 if(scan->generation!=observed_generation) {
  if(observed_generation!=scan_generation)g_diag.scan_coalesced++;
  observed_generation=scan->generation;
 }
 if(queued<2U) {
  static uint32_t last_maze;
  if(maze.run_id && now-last_maze>=400U){
   Put32(payload,maze.run_id);payload[4]=maze.state;payload[5]=maze.cell;payload[6]=maze.next;
   payload[7]=maze.returning;payload[8]=maze.fault;
   Put32(payload+9,maze.outbound_ms);Put32(payload+13,maze.return_ms);
   memcpy(payload+17,maze.map.grid,121);
   if(Enqueue(7,now,138))last_maze=now;
  } else if(now-last_boot>=APP_BT_BOOT_INTERVAL_MS) {
   PackBoot();if(Enqueue(MSG_BOOT,now,48))last_boot=now;
  } else if(now-last_status>=APP_BT_STATUS_INTERVAL_MS) {
   PackStatus(now);if(Enqueue(MSG_STATUS,now,64))last_status=now;
  } else if(now-last_imu>=(g_diag.bt_link_ok?APP_BT_IMU_INTERVAL_MS:200U)) {
   for(i=0;i<3;i++){Put16(payload+2U*i,(uint16_t)imu->accel_mg[i]);Put16(payload+6U+2U*i,(uint16_t)imu->gyro_dps10[i]);}
   Put32(payload+12,(uint32_t)imu->heading_mdeg);Put32(payload+16,imu->sample_seq);
   age=imu->have_sample?(us-imu->timestamp_us)/1000U:65535U;
   Put16(payload+20,(uint16_t)(age>65535U?65535U:age));Put16(payload+22,IMU_MathStatus(imu,us));
   if(Enqueue(MSG_IMU,now,24))last_imu=now;
  } else if(now-last_control>=(g_diag.bt_link_ok?APP_BT_CONTROL_INTERVAL_MS:200U)) {
   PackControl();if(Enqueue(MSG_CONTROL,now,112))last_control=now;
  } else if(g_diag.bt_link_ok && now-last_encoder>=APP_BT_ENCODER_INTERVAL_MS) {
   PackEncoder();if(Enqueue(MSG_ENCODER,now,ENCODER_PAYLOAD_BYTES))last_encoder=now;
  } else if(g_diag.bt_link_ok && scan->generation!=scan_generation && now-last_scan>=APP_BT_SCAN_INTERVAL_MS) {
   Put16(payload,scan->scan_id);Put16(payload+2,SENSOR_SCAN_BINS);Put16(payload+4,0);Put16(payload+6,36000U/SENSOR_SCAN_BINS);
   Put16(payload+8,scan->duration_ms);Put16(payload+10,scan->valid_bins);
   for(i=0;i<SENSOR_SCAN_BINS;i++)Put16(payload+12U+2U*i,scan->distance_mm[i]);
   if(Enqueue(MSG_SCAN,now-(us-scan->timestamp_us)/1000U,(uint16_t)(12U+2U*SENSOR_SCAN_BINS))) {scan_generation=scan->generation;last_scan=now;}
  }
 }
 if(queued && tx[read_slot].state==READY) {
  if(HAL_UART_Transmit_DMA(&huart3,tx[read_slot].data,tx[read_slot].size)==HAL_OK) {
   tx[read_slot].state=IN_FLIGHT;active_since=now;g_diag.bt_tx_started++;
  } else {Fail();}
 }
}
uint32_t Bluetooth_ServiceDelay(void) {
 uint32_t now=HAL_GetTick(),wait=50U;
 uint32_t linked=have_ack && now-ack_ms<APP_BT_ACK_TIMEOUT_MS;
 if(warming)return Telemetry_Wait(now,boot_ms,APP_BT_STARTUP_MS,wait);
 if(recovering)return Due(now,recover_at)?1U:((recover_at-now)<wait?(recover_at-now):wait);
 if(queued && tx[read_slot].state==IN_FLIGHT) {
  wait=Telemetry_Wait(now,active_since,APP_BT_TX_TIMEOUT_MS+1U,wait);
  /* Full buffers need completion, not repeated overdue producer polling. */
  if(queued==2U)return wait;
 }
 wait=Telemetry_Wait(now,last_boot,APP_BT_BOOT_INTERVAL_MS,wait);
 wait=Telemetry_Wait(now,last_status,APP_BT_STATUS_INTERVAL_MS,wait);
 wait=Telemetry_Wait(now,last_imu,linked?APP_BT_IMU_INTERVAL_MS:200U,wait);
 wait=Telemetry_Wait(now,last_control,linked?APP_BT_CONTROL_INTERVAL_MS:200U,wait);
 if(linked) {
  wait=Telemetry_Wait(now,last_encoder,APP_BT_ENCODER_INTERVAL_MS,wait);
  if(g_lidar.latest.generation!=scan_generation)
   wait=Telemetry_Wait(now,last_scan,APP_BT_SCAN_INTERVAL_MS,wait);
 }
 return wait;
}

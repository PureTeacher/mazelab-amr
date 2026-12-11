#include "board.h"
#include "debug_report.h"
#include "lidar.h"
#include "printfDebug.h"
#include "MPU6500.h"
#include "rt_app.h"
#include "oled.h"
#include "boot_record.h"

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *h) {
 if(h->Instance==TIM6)RT_TimerISR();
}
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *h) {if(h->Instance==I2C1){IMU_DriverRxISR();RT_ImuCompleteISR();}}
void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *h) {if(h->Instance==I2C1){IMU_DriverTxISR();RT_ImuCompleteISR();}}
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *h) {if(h->Instance==I2C1)OLED_TxISR();}
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *h) {if(h->Instance==I2C1){
 if(OLED_OwnsBus())OLED_ErrorISR();else {IMU_DriverErrorISR();RT_ImuCompleteISR();}}}
void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *h) {if(h->Instance==USART1)LidarLink_HalfISR(0);}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h) {
 if(h->Instance==USART1)LidarLink_RxISR();
 else if(h->Instance==USART3)Bluetooth_RxISR();
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h) {if(h->Instance==USART3)Bluetooth_TxISR();}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h) {
 uint32_t e=h->ErrorCode,d=0;
 if(h->Instance==USART1) {
  if(e&HAL_UART_ERROR_ORE)g_diag.lidar_uart_ore++;
  if(e&HAL_UART_ERROR_FE)g_diag.lidar_uart_fe++;
  if(e&HAL_UART_ERROR_NE)g_diag.lidar_uart_ne++;
  if(e&HAL_UART_ERROR_PE)g_diag.lidar_uart_pe++;
  if(e&HAL_UART_ERROR_DMA)d=hdma_usart1_rx.ErrorCode;
  if(d&HAL_DMA_ERROR_TE)g_diag.lidar_dma_te++;
  if(d&HAL_DMA_ERROR_DME)g_diag.lidar_dma_dme++;
  if(d&HAL_DMA_ERROR_FE)g_diag.lidar_dma_fe++;
  LidarLink_ErrorISR();
 }else if(h->Instance==USART3) {
  if(e&HAL_UART_ERROR_ORE)g_diag.bt_uart_ore++;
  if(e&HAL_UART_ERROR_FE)g_diag.bt_uart_fe++;
  if(e&HAL_UART_ERROR_NE)g_diag.bt_uart_ne++;
  if(e&HAL_UART_ERROR_PE)g_diag.bt_uart_pe++;
  if(e&HAL_UART_ERROR_DMA)d=hdma_usart3_tx.ErrorCode;
  if(d&HAL_DMA_ERROR_TE)g_diag.bt_dma_te++;
  if(d&HAL_DMA_ERROR_DME)g_diag.bt_dma_dme++;
  if(d&HAL_DMA_ERROR_FE)g_diag.bt_dma_fe++;
  Bluetooth_ErrorISR();
 }
}
int main(void) {
 Boot_RecordEarly();
 Board_Init();Diagnostics_Init();LidarLink_Init();IMU_DriverInit();Bluetooth_Init();
 RT_Start();return 0;
}

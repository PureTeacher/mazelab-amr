#include "board.h"
#include "motor_bench.h"
#include "debug_report.h"
#include "cmsis_os2.h"
extern void xPortSysTickHandler(void);

void NMI_Handler(void) { Board_Fatal(0xF0U); }
void HardFault_Handler(void) { Board_Fatal(0xF1U); }
void MemManage_Handler(void) { Board_Fatal(0xF2U); }
void BusFault_Handler(void) { Board_Fatal(0xF3U); }
void UsageFault_Handler(void) { Board_Fatal(0xF4U); }

void DebugMon_Handler(void) { }

void SysTick_Handler(void) { if(osKernelGetState()==osKernelRunning)xPortSysTickHandler(); }
void TIM7_IRQHandler(void) { if(TIM7->SR & TIM_SR_UIF){TIM7->SR=0;HAL_IncTick();MotorBench_GuardISR();} }
void USART1_IRQHandler(void) { HAL_UART_IRQHandler(&huart1); }
void USART3_IRQHandler(void) { HAL_UART_IRQHandler(&huart3); }
void DMA2_Stream2_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_usart1_rx); }
void DMA1_Stream3_IRQHandler(void)
{
    if (__HAL_DMA_GET_FLAG(&hdma_usart3_tx, DMA_FLAG_TCIF3_7) != RESET &&
        __HAL_DMA_GET_IT_SOURCE(&hdma_usart3_tx, DMA_IT_TC) != RESET)
        g_diag.bt_dma_done++;
    HAL_DMA_IRQHandler(&hdma_usart3_tx);
}
void I2C1_EV_IRQHandler(void) { HAL_I2C_EV_IRQHandler(&hi2c1); }
void I2C1_ER_IRQHandler(void) { HAL_I2C_ER_IRQHandler(&hi2c1); }
void TIM6_DAC_IRQHandler(void) { HAL_TIM_IRQHandler(&htim6); }

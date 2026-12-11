#ifndef BOARD_H
#define BOARD_H
#include "roboConifg.h"
#include "board_config.h"

extern UART_HandleTypeDef huart1, huart3;
extern I2C_HandleTypeDef hi2c1;
extern DMA_HandleTypeDef hdma_usart1_rx, hdma_usart3_tx;
extern TIM_HandleTypeDef htim6, htim5;
extern volatile uint32_t g_board_fault;
typedef struct {
    uint32_t calls, initial_lines, final_lines, pulses, status, elapsed_us;
} BoardI2CBootEvidence;
extern volatile BoardI2CBootEvidence g_i2c_boot;

void Board_Init(void);
void Board_MotorSafeStop(void);
void Board_EncodersRead(uint16_t *left, uint16_t *right);
uint32_t Board_Micros(void);
HAL_StatusTypeDef Board_I2C_Reinit(void);
HAL_StatusTypeDef Board_UART1_Reinit(void);
HAL_StatusTypeDef Board_UART3_Reinit(void);
void Board_Fatal(uint32_t code);
void Error_Handler(void);
#endif

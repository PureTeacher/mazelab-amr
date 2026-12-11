#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "stm32f4xx_hal.h"

#define BOARD_LIDAR_UART        USART1
#define BOARD_LIDAR_GPIO        GPIOA
#define BOARD_LIDAR_TX_PIN      GPIO_PIN_9
#define BOARD_LIDAR_RX_PIN      GPIO_PIN_10
#define BOARD_LIDAR_AF          GPIO_AF7_USART1
#define BOARD_LIDAR_DMA         DMA2_Stream2
#define BOARD_LIDAR_DMA_CHANNEL DMA_CHANNEL_4
#define BOARD_BT_UART           USART3
#define BOARD_BT_GPIO           GPIOC
#define BOARD_BT_TX_PIN         GPIO_PIN_10
#define BOARD_BT_RX_PIN         GPIO_PIN_11
#define BOARD_BT_AF             GPIO_AF7_USART3
#define BOARD_BT_DMA            DMA1_Stream3
#define BOARD_BT_DMA_CHANNEL    DMA_CHANNEL_4
#define BOARD_IMU_I2C           I2C1
#define BOARD_IMU_GPIO          GPIOB
#define BOARD_IMU_SCL_PIN       GPIO_PIN_8
#define BOARD_IMU_SDA_PIN       GPIO_PIN_9
#define BOARD_IMU_AF            GPIO_AF4_I2C1
#define BOARD_LED_GPIO          GPIOA
#define BOARD_LED_PIN           GPIO_PIN_5
#define BOARD_IRQ_LIDAR         6U
#define BOARD_IRQ_I2C           5U
#define BOARD_IRQ_IMU_TIMER     5U
#define BOARD_IRQ_BT            7U

/* W4-W0.2 motor/encoder resources. Right = original Motor-A; left = Motor-B.
   Boot/idle GPIO low; explicit bounded commissioning request enables PWM. */
#define BOARD_RIGHT_PWM_GPIO    GPIOB
#define BOARD_RIGHT_PWM_PIN     GPIO_PIN_6   /* M01: CN5-3 D10, TIM4_CH1 AF2 */
#define BOARD_RIGHT_DIR_GPIO    GPIOB
#define BOARD_RIGHT_DIR_PIN     GPIO_PIN_7   /* M02: CN7-21 */
#define BOARD_LEFT_PWM_GPIO     GPIOA
#define BOARD_LEFT_PWM_PIN      GPIO_PIN_8   /* M03: CN10-23, TIM1_CH1 AF1 */
#define BOARD_LEFT_DIR_GPIO     GPIOB
#define BOARD_LEFT_DIR_PIN      GPIO_PIN_12  /* M04: CN10-16 */
#define BOARD_ENCODER_GPIO      GPIOA
#define BOARD_RIGHT_ENC_TIM     TIM3
#define BOARD_RIGHT_ENC_A       GPIO_PIN_6   /* E01: CN10-13 */
#define BOARD_RIGHT_ENC_B       GPIO_PIN_7   /* E02: CN10-15 */
#define BOARD_RIGHT_ENC_AF      GPIO_AF2_TIM3
#define BOARD_LEFT_ENC_TIM      TIM2
#define BOARD_LEFT_ENC_A        GPIO_PIN_0   /* E03: CN7-28 */
#define BOARD_LEFT_ENC_B        GPIO_PIN_1   /* E04: CN7-30 */
#define BOARD_LEFT_ENC_AF       GPIO_AF1_TIM2
#define BOARD_ENCODER_FILTER    15U

#endif

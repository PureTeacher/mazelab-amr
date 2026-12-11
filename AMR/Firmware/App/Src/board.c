#include "board.h"
#include "motor_bench.h"
#include "i2c_clear.h"
#include "boot_record.h"

UART_HandleTypeDef huart1, huart3;
I2C_HandleTypeDef hi2c1;
DMA_HandleTypeDef hdma_usart1_rx, hdma_usart3_tx;
TIM_HandleTypeDef htim6, htim5;
static TIM_HandleTypeDef encoder_left, encoder_right;
volatile uint32_t g_board_fault;
volatile BoardI2CBootEvidence g_i2c_boot;

static void Check(HAL_StatusTypeDef status, uint32_t code)
{
    if (status != HAL_OK) Board_Fatal(code);
}

void HAL_MspInit(void)
{
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
}

static void Clock_Init(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM = 16; osc.PLL.PLLN = 336;
    osc.PLL.PLLP = RCC_PLLP_DIV4; osc.PLL.PLLQ = 7; osc.PLL.PLLR = 2;
    Check(HAL_RCC_OscConfig(&osc), 10);
    clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    Check(HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2), 11);
    __HAL_RCC_TIMCLKPRESCALER(RCC_TIMPRES_DESACTIVATED);
    SystemCoreClockUpdate();
    if (HAL_RCC_GetHCLKFreq() != APP_SYSCLK_HZ ||
        HAL_RCC_GetPCLK1Freq() * 2U != APP_TIMER_HZ ||
        HAL_RCC_GetPCLK2Freq() != APP_SYSCLK_HZ) Board_Fatal(12);
    HAL_NVIC_SetPriority(SysTick_IRQn, 15, 0);
}

static HAL_StatusTypeDef UART_Config(UART_HandleTypeDef *uart, uint32_t baud)
{
    uart->Init.BaudRate = baud;
    uart->Init.WordLength = UART_WORDLENGTH_8B;
    uart->Init.StopBits = UART_STOPBITS_1;
    uart->Init.Parity = UART_PARITY_NONE;
    uart->Init.Mode = UART_MODE_TX_RX;
    uart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    uart->Init.OverSampling = UART_OVERSAMPLING_16;
    return HAL_UART_Init(uart);
}

void HAL_UART_MspInit(UART_HandleTypeDef *uart)
{
    GPIO_InitTypeDef gpio = {0};
    DMA_HandleTypeDef *dma;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    if (uart->Instance == BOARD_LIDAR_UART) {
        __HAL_RCC_USART1_CLK_ENABLE();
        gpio.Pin = BOARD_LIDAR_TX_PIN | BOARD_LIDAR_RX_PIN;
        gpio.Alternate = BOARD_LIDAR_AF;
        HAL_GPIO_Init(BOARD_LIDAR_GPIO, &gpio);
        dma = &hdma_usart1_rx;
        dma->Instance = BOARD_LIDAR_DMA;
        dma->Init.Channel = BOARD_LIDAR_DMA_CHANNEL;
        dma->Init.Direction = DMA_PERIPH_TO_MEMORY;
        dma->Init.Mode = DMA_CIRCULAR;
        dma->Init.Priority = DMA_PRIORITY_VERY_HIGH;
        __HAL_LINKDMA(uart, hdmarx, hdma_usart1_rx);
    } else if (uart->Instance == BOARD_BT_UART) {
        __HAL_RCC_USART3_CLK_ENABLE();
        gpio.Pin = BOARD_BT_TX_PIN | BOARD_BT_RX_PIN;
        gpio.Alternate = BOARD_BT_AF;
        HAL_GPIO_Init(BOARD_BT_GPIO, &gpio);
        dma = &hdma_usart3_tx;
        dma->Instance = BOARD_BT_DMA;
        dma->Init.Channel = BOARD_BT_DMA_CHANNEL;
        dma->Init.Direction = DMA_MEMORY_TO_PERIPH;
        dma->Init.Mode = DMA_NORMAL;
        dma->Init.Priority = DMA_PRIORITY_LOW;
        __HAL_LINKDMA(uart, hdmatx, hdma_usart3_tx);
    } else return;
    dma->Init.PeriphInc = DMA_PINC_DISABLE;
    dma->Init.MemInc = DMA_MINC_ENABLE;
    dma->Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    dma->Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    dma->Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    dma->Init.MemBurst = DMA_MBURST_SINGLE;
    dma->Init.PeriphBurst = DMA_PBURST_SINGLE;
    Check(HAL_DMA_Init(dma), uart->Instance == USART1 ? 21U : 22U);
}

void HAL_I2C_MspInit(I2C_HandleTypeDef *i2c)
{
    GPIO_InitTypeDef gpio = {0};
    if (i2c->Instance != BOARD_IMU_I2C) return;
    __HAL_RCC_I2C1_CLK_ENABLE();
    gpio.Pin = BOARD_IMU_SCL_PIN | BOARD_IMU_SDA_PIN;
    gpio.Mode = GPIO_MODE_AF_OD;
    /* Bias an unplugged bus idle for the USB-only stage. These weak internal
       pulls do NOT replace the modules' verified external I2C pull-ups. */
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = BOARD_IMU_AF;
    HAL_GPIO_Init(BOARD_IMU_GPIO, &gpio);
}

static void I2C_BootSet(void *context, uint32_t line, uint32_t release)
{
    uint16_t pin = line == I2C_CLEAR_SCL ? BOARD_IMU_SCL_PIN : BOARD_IMU_SDA_PIN;
    (void)context;
    HAL_GPIO_WritePin(BOARD_IMU_GPIO, pin, release ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static uint32_t I2C_BootRead(void *context)
{
    uint32_t value = BOARD_IMU_GPIO->IDR;
    (void)context;
    return ((value & BOARD_IMU_SCL_PIN) ? I2C_CLEAR_SCL : 0U) |
           ((value & BOARD_IMU_SDA_PIN) ? I2C_CLEAR_SDA : 0U);
}

static void I2C_BootDelay(void *context, uint32_t us)
{
    uint32_t start = Board_Micros();
    (void)context;
    while ((uint32_t)(Board_Micros() - start) < us) { __NOP(); }
}

static void I2C_BootClear(void)
{
    GPIO_InitTypeDef gpio = {0};
    const I2CClearIO io = {0, I2C_BootSet, I2C_BootRead, I2C_BootDelay};
    I2CClearReport report;
    uint32_t start = Board_Micros();
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_I2C1_FORCE_RESET();
    /* Release latches BEFORE selecting open drain output. All motors are off,
       scheduler not started; runtime recovery remains mutex-owned elsewhere. */
    gpio.Pin = BOARD_IMU_SCL_PIN | BOARD_IMU_SDA_PIN;
    HAL_GPIO_WritePin(BOARD_IMU_GPIO, gpio.Pin, GPIO_PIN_SET);
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(BOARD_IMU_GPIO, &gpio);
    report = I2C_ClearBoot(&io);
    ++g_i2c_boot.calls;
    g_i2c_boot.initial_lines = report.initial_lines;
    g_i2c_boot.final_lines = report.final_lines;
    g_i2c_boot.pulses = report.pulses;
    g_i2c_boot.status = report.status;
    g_i2c_boot.elapsed_us = Board_Micros() - start;
    __HAL_RCC_I2C1_RELEASE_RESET();
    if (report.status > I2C_CLEAR_RECOVERED || report.final_lines != 3U)
        Board_Fatal(0xEEU);
}

static HAL_StatusTypeDef I2C_Config(void)
{
    hi2c1.Instance = BOARD_IMU_I2C;
    hi2c1.Init.ClockSpeed = I2C_HZ;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    return HAL_I2C_Init(&hi2c1);
}

static void Timers_Init(void)
{
    __HAL_RCC_TIM5_CLK_ENABLE();
    __HAL_RCC_TIM6_CLK_ENABLE();
    htim5.Instance = TIM5;
    htim5.Init.Prescaler = APP_TIMER_HZ / 1000000U - 1U;
    htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim5.Init.Period = 0xFFFFFFFFU;
    htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    Check(HAL_TIM_Base_Init(&htim5), 40);
    Check(HAL_TIM_Base_Start(&htim5), 41);
    htim6.Instance = TIM6;
    htim6.Init.Prescaler = APP_TIMER_HZ / 10000U - 1U;
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6.Init.Period = 10000U / IMU_HZ - 1U;
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    Check(HAL_TIM_Base_Init(&htim6), 42);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
}

static void IRQ_Enable(IRQn_Type irq, uint32_t priority)
{
    HAL_NVIC_ClearPendingIRQ(irq);
    HAL_NVIC_SetPriority(irq, priority, 0);
    HAL_NVIC_EnableIRQ(irq);
}

void Board_MotorSafeStop(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /* Load the output latch before selecting output mode. This also disconnects
       any timer alternate function on a fatal path. No HAL timebase is needed. */
    HAL_GPIO_WritePin(BOARD_RIGHT_PWM_GPIO, BOARD_RIGHT_PWM_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BOARD_RIGHT_DIR_GPIO, BOARD_RIGHT_DIR_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BOARD_LEFT_PWM_GPIO, BOARD_LEFT_PWM_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BOARD_LEFT_DIR_GPIO, BOARD_LEFT_DIR_PIN, GPIO_PIN_RESET);
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Pin = BOARD_RIGHT_PWM_PIN | BOARD_RIGHT_DIR_PIN | BOARD_LEFT_DIR_PIN;
    HAL_GPIO_Init(GPIOB, &gpio);
    gpio.Pin = BOARD_LEFT_PWM_PIN;
    HAL_GPIO_Init(GPIOA, &gpio);
}

static void Encoder_Init(TIM_HandleTypeDef *timer, TIM_TypeDef *instance,
                         uint32_t pins, uint32_t alternate, uint32_t code)
{
    GPIO_InitTypeDef gpio = {0};
    TIM_Encoder_InitTypeDef enc = {0};
    gpio.Pin = pins;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLDOWN; /* stable when unplugged; verify real A/B levels */
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = alternate;
    HAL_GPIO_Init(BOARD_ENCODER_GPIO, &gpio);
    timer->Instance = instance;
    timer->Init.Prescaler = 0;
    timer->Init.CounterMode = TIM_COUNTERMODE_UP;
    /* Use modulo 65536 on BOTH timers, including the 32-bit TIM2. */
    timer->Init.Period = 65535U;
    timer->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    timer->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    enc.EncoderMode = TIM_ENCODERMODE_TI12;
    enc.IC1Polarity = TIM_ICPOLARITY_RISING; /* noninverted input, TI12 counts x4 */
    enc.IC2Polarity = TIM_ICPOLARITY_RISING;
    enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler = TIM_ICPSC_DIV1;
    enc.IC2Prescaler = TIM_ICPSC_DIV1;
    enc.IC1Filter = BOARD_ENCODER_FILTER;
    enc.IC2Filter = BOARD_ENCODER_FILTER;
    Check(HAL_TIM_Encoder_Init(timer, &enc), code);
    __HAL_TIM_SET_COUNTER(timer, 0);
    Check(HAL_TIM_Encoder_Start(timer, TIM_CHANNEL_ALL), code + 1U);
}

static void Encoders_Init(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    Encoder_Init(&encoder_left, BOARD_LEFT_ENC_TIM,
                 BOARD_LEFT_ENC_A | BOARD_LEFT_ENC_B, BOARD_LEFT_ENC_AF, 50);
    Encoder_Init(&encoder_right, BOARD_RIGHT_ENC_TIM,
                 BOARD_RIGHT_ENC_A | BOARD_RIGHT_ENC_B, BOARD_RIGHT_ENC_AF, 52);
    /* No edge/update IRQ and no DMA: the control task samples both every 10 ms. */
}

void Board_EncodersRead(uint16_t *left, uint16_t *right)
{
    *left = (uint16_t)__HAL_TIM_GET_COUNTER(&encoder_left);
    *right = (uint16_t)__HAL_TIM_GET_COUNTER(&encoder_right);
}

void Board_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    HAL_Init();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    Board_MotorSafeStop();
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
    gpio.Pin = BOARD_LED_PIN; gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(BOARD_LED_GPIO, &gpio);
    HAL_GPIO_WritePin(BOARD_LED_GPIO, BOARD_LED_PIN, GPIO_PIN_RESET);
    Clock_Init();
    Timers_Init();
    Encoders_Init();
    MotorBench_Init(); /* timers configured, PWM pins remain low GPIO */
    Boot_RecordSafe(MotorBench_OutputsIdle());
    if (!g_boot.startup_outputs_idle) Board_Fatal(0xB001U);
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();
    huart1.Instance = BOARD_LIDAR_UART;
    huart3.Instance = BOARD_BT_UART;
    Check(UART_Config(&huart1, LIDAR_BAUD), 23);
    Check(UART_Config(&huart3, BT_BAUD), 24);
    I2C_BootClear();
    Check(I2C_Config(), 30);
    IRQ_Enable(DMA2_Stream2_IRQn, BOARD_IRQ_LIDAR);
    IRQ_Enable(USART1_IRQn, BOARD_IRQ_LIDAR);
    IRQ_Enable(I2C1_EV_IRQn, BOARD_IRQ_I2C);
    IRQ_Enable(I2C1_ER_IRQn, BOARD_IRQ_I2C);
    IRQ_Enable(TIM6_DAC_IRQn, BOARD_IRQ_IMU_TIMER);
    IRQ_Enable(DMA1_Stream3_IRQn, BOARD_IRQ_BT);
    IRQ_Enable(USART3_IRQn, BOARD_IRQ_BT);
}

uint32_t Board_Micros(void) { return TIM5->CNT; }

HAL_StatusTypeDef Board_I2C_Reinit(void)
{
    HAL_StatusTypeDef status;
    HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
    (void)HAL_I2C_DeInit(&hi2c1);
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    status = I2C_Config();
    IRQ_Enable(I2C1_EV_IRQn, BOARD_IRQ_I2C);
    IRQ_Enable(I2C1_ER_IRQn, BOARD_IRQ_I2C);
    return status;
}

static HAL_StatusTypeDef UART_Reinit(UART_HandleTypeDef *uart,
    DMA_HandleTypeDef *dma, IRQn_Type uart_irq, IRQn_Type dma_irq,
    uint32_t priority, uint32_t baud)
{
    HAL_StatusTypeDef status;
    uint32_t started;
    HAL_NVIC_DisableIRQ(uart_irq); HAL_NVIC_DisableIRQ(dma_irq);
    CLEAR_BIT(uart->Instance->CR3, USART_CR3_DMAR | USART_CR3_DMAT);
    __HAL_DMA_DISABLE(dma);
    started = Board_Micros();
    while ((dma->Instance->CR & DMA_SxCR_EN) != 0U) {
        if ((uint32_t)(Board_Micros() - started) >= 100U) {
            IRQ_Enable(uart_irq, priority); IRQ_Enable(dma_irq, priority);
            return HAL_TIMEOUT;
        }
    }
    /* Hardware EN is now clear; finish HAL's stream ownership before DeInit. */
    if (dma->State == HAL_DMA_STATE_BUSY) (void)HAL_DMA_Abort(dma);
    (void)HAL_UART_DeInit(uart);
    if (uart->Instance == USART1) {
        __HAL_RCC_USART1_FORCE_RESET(); __HAL_RCC_USART1_RELEASE_RESET();
    } else {
        __HAL_RCC_USART3_FORCE_RESET(); __HAL_RCC_USART3_RELEASE_RESET();
    }
    status = HAL_DMA_DeInit(dma);
    if (status != HAL_OK) {
        IRQ_Enable(uart_irq, priority); IRQ_Enable(dma_irq, priority);
        return status;
    }
    status = UART_Config(uart, baud);
    IRQ_Enable(uart_irq, priority); IRQ_Enable(dma_irq, priority);
    return status;
}

HAL_StatusTypeDef Board_UART1_Reinit(void)
{
    return UART_Reinit(&huart1, &hdma_usart1_rx, USART1_IRQn,
        DMA2_Stream2_IRQn, BOARD_IRQ_LIDAR, LIDAR_BAUD);
}

HAL_StatusTypeDef Board_UART3_Reinit(void)
{
    return UART_Reinit(&huart3, &hdma_usart3_tx, USART3_IRQn,
        DMA1_Stream3_IRQn, BOARD_IRQ_BT, BT_BAUD);
}

void Board_Fatal(uint32_t code)
{
    __disable_irq();
    if (!g_board_fault) g_board_fault = code;
    Board_MotorSafeStop();
    Boot_RecordFatal(code);
    for (;;) { __NOP(); }
}

void Error_Handler(void) { Board_Fatal(1); }

/* Independent 1 ms HAL timebase; never calls the RTOS. */
HAL_StatusTypeDef HAL_InitTick(uint32_t priority) {
 uint32_t clk=HAL_RCC_GetPCLK1Freq();TIM_HandleTypeDef timer={0};(void)priority;
 if((RCC->CFGR & RCC_CFGR_PPRE1)!=0)clk*=2;
 __HAL_RCC_TIM7_CLK_ENABLE();timer.Instance=TIM7;timer.Init.Prescaler=clk/1000000U-1U;
 timer.Init.Period=999;timer.Init.CounterMode=TIM_COUNTERMODE_UP;
 if(HAL_TIM_Base_Init(&timer)!=HAL_OK)return HAL_ERROR;
 __HAL_TIM_CLEAR_FLAG(&timer,TIM_FLAG_UPDATE);HAL_NVIC_SetPriority(TIM7_IRQn,4,0);HAL_NVIC_EnableIRQ(TIM7_IRQn);
 return HAL_TIM_Base_Start_IT(&timer);
}
void HAL_SuspendTick(void){TIM7->DIER &= ~TIM_DIER_UIE;}
void HAL_ResumeTick(void){TIM7->DIER |= TIM_DIER_UIE;}

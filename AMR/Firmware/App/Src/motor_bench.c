#include "motor_bench.h"
#include "motor_core.h"
#include "board.h"

volatile MotorRequest g_motor_request;
volatile MotorEvidence g_motor;
static MotorCore motor;
static uint32_t ready, applied[2];

uint32_t MotorBench_OutputsIdle(void)
{
 uint32_t am=GPIOA->MODER,bm=GPIOB->MODER;
 return ready && !g_motor.active && !g_motor.phase_left && !g_motor.phase_right &&
  ((am>>16)&3U)==1U && ((bm>>12)&3U)==1U && ((bm>>14)&3U)==1U && ((bm>>24)&3U)==1U &&
  !(GPIOA->ODR&GPIO_PIN_8) && !(GPIOB->ODR&(GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_12)) &&
  !(TIM1->CR1&TIM_CR1_CEN) && !(TIM4->CR1&TIM_CR1_CEN) &&
  !(TIM1->CCER&TIM_CCER_CC1E) && !(TIM4->CCER&TIM_CCER_CC1E) && !(TIM1->BDTR&TIM_BDTR_MOE);
}

static void Publish(void)
{
    g_motor.active=motor.active;
    g_motor.phase_left=motor.wheel[0].phase; g_motor.phase_right=motor.wheel[1].phase;
    g_motor.duty_left=motor.wheel[0].duty; g_motor.duty_right=motor.wheel[1].duty;
    g_motor.compare_left=MotorCore_Compare(&motor.wheel[0]);
    g_motor.compare_right=MotorCore_Compare(&motor.wheel[1]);
    g_motor.started_at_ms=motor.started_at; g_motor.duration_ms=motor.duration_ms;
}
static void Coast(unsigned side)
{
    TIM_TypeDef *timer=side?TIM4:TIM1;
    uint32_t pin=side?GPIO_PIN_6:GPIO_PIN_8;
    uint32_t dir=side?GPIO_PIN_7:GPIO_PIN_12;
    GPIO_TypeDef *gpio=side?GPIOB:GPIOA;
    uint32_t shift=side?12U:16U;
    /* First match IN1 to IN2 (11 brake or 00 coast). Right pair goes low
       atomically. Left pair spans ports: two consecutive bus writes, IRQs
       masked by caller. Electrical transitions still require scope validation. */
    gpio->BSRR=(GPIOB->ODR & dir)?pin:pin<<16;
    MODIFY_REG(gpio->MODER,3UL<<shift,1UL<<shift);
    if (side) GPIOB->BSRR=(pin|dir)<<16;
    else { GPIOB->BSRR=dir<<16; GPIOA->BSRR=pin<<16; }
    timer->CR1 &= ~TIM_CR1_CEN; timer->CCER &= ~TIM_CCER_CC1E;
    if (!side) timer->BDTR &= ~TIM_BDTR_MOE;
    timer->CCR1=0; applied[side]=MOTOR_COAST;
}
static void Apply(unsigned side)
{
    MotorWheel *w=&motor.wheel[side];
    TIM_TypeDef *timer=side?TIM4:TIM1;
    GPIO_TypeDef *gpio=side?GPIOB:GPIOA;
    uint32_t pin=side?GPIO_PIN_6:GPIO_PIN_8, dir=side?GPIO_PIN_7:GPIO_PIN_12;
    uint32_t shift=side?12U:16U;
    if (w->phase==MOTOR_COAST || w->phase==MOTOR_WAIT) {
        if (applied[side]!=MOTOR_COAST) Coast(side);
        return;
    }
    if (w->phase==MOTOR_WAKE) {
        if (applied[side]!=MOTOR_WAKE) {
            Coast(side);
            /* Reuse the prior AT8236 11 wake; held until a later 10 ms tick. */
            if (side) GPIOB->BSRR=pin|dir;
            else { GPIOA->BSRR=pin; GPIOB->BSRR=dir; }
        }
    } else if (applied[side]!=MOTOR_RUN) {
        /* Entry is 11. A valid waveform at CNT=0 precedes lowering DIR. */
        timer->CR1 &= ~TIM_CR1_CEN;
        timer->CCR1=MotorCore_Compare(w); timer->EGR=TIM_EGR_UG;
        timer->CNT=0; timer->SR=0; timer->CCER |= TIM_CCER_CC1E;
        if (!side) timer->BDTR |= TIM_BDTR_MOE;
        MODIFY_REG(gpio->MODER,3UL<<shift,2UL<<shift);
        if (w->direction>0) GPIOB->BSRR=dir<<16;
        timer->CR1 |= TIM_CR1_CEN;
    } else timer->CCR1=MotorCore_Compare(w); /* preload, next 50 us boundary */
    applied[side]=w->phase;
}
static void Stop(uint32_t now)
{
    MotorCore_Stop(&motor,now); Coast(0); Coast(1); Publish();
}
static void Expire(uint32_t reason, uint32_t now)
{
    if (reason==1U) g_motor.timed_out++; else g_motor.heartbeat_stops++;
    Stop(now);
}
void MotorBench_Init(void)
{
    GPIO_InitTypeDef gpio={0};
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    Board_MotorSafeStop();
    __HAL_RCC_TIM1_CLK_ENABLE(); __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_TIM1_FORCE_RESET(); __HAL_RCC_TIM1_RELEASE_RESET();
    __HAL_RCC_TIM4_FORCE_RESET(); __HAL_RCC_TIM4_RELEASE_RESET();
    TIM1->PSC=TIM4->PSC=0;
    TIM1->ARR=TIM4->ARR=MOTOR_PWM_COUNTS-1U;
    TIM1->CCMR1=TIM4->CCMR1=TIM_CCMR1_OC1M_1|TIM_CCMR1_OC1M_2|TIM_CCMR1_OC1PE;
    TIM1->CR1=TIM4->CR1=TIM_CR1_ARPE;
    TIM1->EGR=TIM4->EGR=TIM_EGR_UG; TIM1->SR=TIM4->SR=0;
    /* Set AFR only. Keep MODER=GPIO and channel/MOE/CEN off at boot. */
    MODIFY_REG(GPIOB->AFR[0],15UL<<24,2UL<<24); /* PB6 TIM4_CH1 AF2 */
    MODIFY_REG(GPIOA->AFR[1],15UL,1UL);         /* PA8 TIM1_CH1 AF1 */
    gpio.Mode=GPIO_MODE_OUTPUT_PP; gpio.Pull=GPIO_PULLDOWN;
    gpio.Speed=GPIO_SPEED_FREQ_HIGH;
    gpio.Pin=GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_12; HAL_GPIO_Init(GPIOB,&gpio);
    gpio.Pin=GPIO_PIN_8; HAL_GPIO_Init(GPIOA,&gpio);
    MotorCore_Init(&motor,HAL_GetTick()); Stop(HAL_GetTick()); ready=1;
    __DSB(); __set_PRIMASK(mask);
}
void MotorBench_Stop(void)
{
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    /* Consume a published request too: STOP must not leave a queued start. */
    g_motor.last_sequence=g_motor_request.commit; g_motor_request.commit=0;
    if (ready) { if (motor.active) g_motor.cancelled++; Stop(HAL_GetTick()); }
    __DSB(); __set_PRIMASK(mask);
}
int MotorBench_ClosedBegin(unsigned side,uint32_t duration_ms)
{
    uint32_t mask=__get_PRIMASK();int ok;
    __disable_irq();
    ok=ready && !g_board_fault && !g_motor_request.commit &&
       MotorBench_OutputsIdle() && MotorCore_ClosedBegin(&motor,side,duration_ms,HAL_GetTick());
    if(ok) {g_motor.accepted++;Publish();}
    else if(ready) {g_motor.rejected++;Stop(HAL_GetTick());}
    __DSB();__set_PRIMASK(mask);return ok;
}
int MotorBench_ClosedSet(int32_t left,int32_t right)
{
    uint32_t mask=__get_PRIMASK();int ok;
    __disable_irq();
    ok=ready && !g_board_fault && MotorCore_ClosedSet(&motor,left,right,HAL_GetTick());
    if(!ok && ready)Stop(HAL_GetTick());
    /* Actual hardware apply remains in the 10 ms Control service. */
    __DSB();__set_PRIMASK(mask);return ok;
}
int MotorBench_NavBegin(uint32_t duration_ms)
{
    uint32_t mask=__get_PRIMASK();int ok;__disable_irq();
    ok=ready && !g_board_fault && !g_motor_request.commit &&
       MotorBench_OutputsIdle() && MotorCore_NavBegin(&motor,duration_ms,HAL_GetTick());
    if(ok){g_motor.accepted++;Publish();}
    else if(ready){g_motor.rejected++;Stop(HAL_GetTick());}
    __DSB();__set_PRIMASK(mask);return ok;
}
int MotorBench_NavSet(int32_t left,int32_t right)
{
    return MotorBench_ClosedSet(left,right);
}
void MotorBench_ReadSignedDuty(int32_t *left,int32_t *right)
{
    uint32_t mask=__get_PRIMASK();__disable_irq();
    *left=motor.wheel[0].phase==MOTOR_RUN?(int32_t)motor.wheel[0].duty*motor.wheel[0].direction:0;
    *right=motor.wheel[1].phase==MOTOR_RUN?(int32_t)motor.wheel[1].duty*motor.wheel[1].direction:0;
    __set_PRIMASK(mask);
}
void MotorBench_Service(uint32_t epoch)
{
    uint32_t mask=__get_PRIMASK(),now,sequence,reason;
    MotorRequest request;
    __disable_irq();
    if (!ready) { __set_PRIMASK(mask); return; }
    now=HAL_GetTick();
    reason=MotorCore_Expired(&motor,now);
    if (reason) Expire(reason,now);
    sequence=g_motor_request.commit;
    if (sequence && sequence!=g_motor.last_sequence) {
        request=g_motor_request; __DMB();
        if (sequence==g_motor_request.commit) {
            g_motor.last_sequence=sequence;
            if (g_board_fault || request.token!=MOTOR_REQUEST_TOKEN ||
                request.seal!=(sequence^MOTOR_REQUEST_TOKEN) || request.epoch!=epoch ||
                !MotorCore_Begin(&motor,request.left_permille,request.right_permille,
                                 request.duration_ms,now)) {
                g_motor.rejected++; Stop(now);
            } else g_motor.accepted++;
        }
    }
    if (g_board_fault) Stop(now);
    else { MotorCore_Tick(&motor,now); Apply(0); Apply(1); Publish(); }
    __DSB(); __set_PRIMASK(mask);
}
void MotorBench_GuardISR(void)
{
    uint32_t reason;
    if (!ready || !motor.active) return;
    reason=MotorCore_Expired(&motor,HAL_GetTick());
    if (reason) Expire(reason,HAL_GetTick());
}

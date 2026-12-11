#include "boot_record.h"
#include "board.h"
#include <string.h>

volatile BootEvidence g_boot;
#if defined(__CC_ARM)
__attribute__((section(".noinit.boot"),zero_init,aligned(8)))
#else
__attribute__((section(".noinit.boot"),used,aligned(8)))
#endif
volatile BootStorage g_boot_retained;
static BootContext context;

static uint32_t GPIOIdle(void)
{
 uint32_t am=GPIOA->MODER,bm=GPIOB->MODER;
 return ((am>>16)&3U)==1U && ((bm>>12)&3U)==1U && ((bm>>14)&3U)==1U && ((bm>>24)&3U)==1U &&
        !(GPIOA->ODR&GPIO_PIN_8) && !(GPIOB->ODR&(GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_12));
}
void Boot_RecordEarly(void)
{
 uint32_t raw=RCC->CSR;BootRetainedSlot previous;uint32_t valid;
 const volatile uint32_t *uid=(const volatile uint32_t *)UID_BASE;
 /* First operation is the raw read, before HAL/clock initialization. GPIO
    stop requires neither HAL tick nor RTOS and precedes CRC/record work. */
 Board_MotorSafeStop();
 valid=BootCore_Begin(&context,&g_boot_retained,APP_FW_VERSION,BOOT_BUILD_ID,raw,&previous);
 memset((void *)&g_boot,0,sizeof(g_boot));
 g_boot.fw_version=APP_FW_VERSION;g_boot.build_id=BOOT_BUILD_ID;g_boot.schema=BOOT_SCHEMA;
 g_boot.boot_seq=context.current.boot_seq;g_boot.retained_valid=valid;g_boot.raw_rcc_csr=raw;
 g_boot.uid0=uid[0];g_boot.uid1=uid[1];g_boot.uid2=uid[2];
 g_boot.early_gpio_idle=GPIOIdle();g_boot.previous_fatal=previous.fatal_code;
 g_boot.prior_active=previous.active;g_boot.prior_epoch=previous.epoch;
 g_boot.prior_uptime_ms=previous.uptime_ms;g_boot.prior_outputs_idle=previous.outputs_idle;
 g_boot.prior_raw_rcc_csr=previous.raw_rcc_csr;g_boot.prior_fault=previous.fault;
 /* Both the current boot and accepted previous evidence now exist. Reset
    flags are sticky: clear once here, never opportunistically in telemetry. */
 __DSB();__HAL_RCC_CLEAR_RESET_FLAGS();__DSB();
 g_boot.csr_after_clear=RCC->CSR;
 g_boot.flags_cleared=(g_boot.csr_after_clear&BOOT_RESET_FLAGS_MASK)==0U;
}
void Boot_RecordSafe(uint32_t outputs_idle)
{
 /* Board_Init is the only caller, before the Control task exists. The
    journal has one ordinary writer; neither CRC nor slot copying needs an
    interrupt mask. A fatal exception records once and never resumes here. */
 if(context.ready){
  g_boot.startup_safe_checked=1U;g_boot.startup_outputs_idle=outputs_idle?1U:0U;
  BootCore_Safe(&context,&g_boot_retained,outputs_idle);
 }
 __DSB();
}
void Boot_RecordMotor(uint32_t active,uint32_t epoch,uint32_t uptime_ms)
{
 /* Only ControlTrace_Record in the Control task writes normal updates.
    Keep UART/DMA/timer IRQs serviceable during the 92-byte bitwise CRC and
    96-byte slot copy. BootCore publishes the aligned 32-bit commit last;
    the other complete slot survives reset at any intermediate byte.
    Board_Fatal disables IRQs, stops motors, overwrites the pending slot,
    and never returns, so an interrupted normal write cannot overwrite it. */
 if(context.ready&&!context.current.fatal_code){
  g_boot.current_active=active?1U:0U;g_boot.current_epoch=epoch;g_boot.current_uptime_ms=uptime_ms;
  BootCore_Motor(&context,&g_boot_retained,active,epoch,uptime_ms);
 }
 __DSB();
}
void Boot_RecordFatal(uint32_t code)
{
 BootFault fault;
 /* Called AFTER Board_MotorSafeStop and with interrupts disabled. Capture
    SCB status; MSP/PSP are observed stack pointers, not a decoded fault PC. */
 if(g_boot.current_fatal)return;
 fault.cfsr=SCB->CFSR;fault.hfsr=SCB->HFSR;fault.dfsr=SCB->DFSR;fault.afsr=SCB->AFSR;
 fault.mmfar=SCB->MMFAR;fault.bfar=SCB->BFAR;fault.icsr=SCB->ICSR;fault.shcsr=SCB->SHCSR;
 fault.ipsr=__get_IPSR();fault.msp=__get_MSP();fault.psp=__get_PSP();fault.control=__get_CONTROL();
 g_boot.current_fatal=code;g_boot.current_fault=fault;g_boot.fatal_outputs_idle=GPIOIdle();
 BootCore_Fatal(&context,&g_boot_retained,code,&fault,g_boot.fatal_outputs_idle);__DSB();
 /* Preserve evidence and remain stopped; this routine never resets the MCU. */
}

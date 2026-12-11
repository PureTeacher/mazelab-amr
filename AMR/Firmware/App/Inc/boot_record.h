#ifndef W4_BOOT_RECORD_H
#define W4_BOOT_RECORD_H
#include "boot_core.h"

/* First twelve u32 fields are stable for the compact BOOT telemetry frame. */
typedef struct {
 uint32_t fw_version,build_id,boot_seq,retained_valid,raw_rcc_csr,previous_fatal;
 uint32_t startup_outputs_idle,uid0,uid1,uid2,prior_active,prior_epoch;
 uint32_t schema,early_gpio_idle,startup_safe_checked,flags_cleared,csr_after_clear;
 uint32_t prior_uptime_ms,prior_outputs_idle,prior_raw_rcc_csr;
 BootFault prior_fault;
 uint32_t current_fatal,fatal_outputs_idle,current_active,current_epoch,current_uptime_ms;
 BootFault current_fault;
} BootEvidence;
extern volatile BootEvidence g_boot;
extern volatile BootStorage g_boot_retained;
void Boot_RecordEarly(void);
void Boot_RecordSafe(uint32_t outputs_idle);
void Boot_RecordFatal(uint32_t code);
void Boot_RecordMotor(uint32_t active,uint32_t epoch,uint32_t uptime_ms);
#endif

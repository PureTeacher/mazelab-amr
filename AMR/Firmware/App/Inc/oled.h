#ifndef W4_OLED_H
#define W4_OLED_H
#include <stdint.h>
#include "oled_frame.h"
enum {OLED_WAIT,OLED_PROBING,OLED_ABSENT,OLED_AMBIGUOUS,OLED_INITIALIZING,OLED_READY,OLED_FAULT};
typedef struct {
 uint32_t calls,last_us,min_period_us,max_period_us,max_duration_us,late,stack_free;
 uint32_t state,profile,address,probe_attempts,probe_nacks,probe_mask;
 uint32_t frames,transfers_started,completed,bytes,errors,nacks,timeouts,recoveries;
 uint32_t lock_wait_max_us,lock_hold_max_us,tx_max_us,frame_max_us,last_error;
 uint32_t callbacks_without_owner,bus_stuck,init_runs;
} OLED_Evidence;
/* Separate ABI: existing display diagnostics retain their original layout. */
typedef struct {
 uint32_t attempts,successes,exhausted,failures,next_retry_ms;
 uint32_t last_failure_ms,last_success_ms,healthy_frames;
} OLED_RetryEvidence;
/* Separate, versioned ABI. Task-context observations only; SWD reads are not
   atomic. Inheritance counts are evidence only after a real-board capture. */
typedef struct {
 uint32_t version,transaction_sequence,released_sequence,held;
 uint32_t base_priority,owner_priority_before_release,owner_priority_max,priority_after_release;
 uint32_t inherit_observed,restored_after_inherit,priority_errors,last_inherit_sequence;
 uint32_t last_hold_us,max_hold_us,last_wait_us,max_wait_us;
} I2C_LockEvidence;
extern volatile OLED_Evidence g_oled;
extern volatile OLED_RetryEvidence g_oled_retry;
extern volatile I2C_LockEvidence g_i2c_lock_evidence;
void OLED_Task(void *arg);
int OLED_OwnsBus(void);
void OLED_TxISR(void);
void OLED_ErrorISR(void);
#endif

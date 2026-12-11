#ifndef W4_BOOT_CORE_H
#define W4_BOOT_CORE_H
#include <stddef.h>
#include <stdint.h>

#define BOOT_SCHEMA 1U
#define BOOT_BUILD_ID 0x26121117U
#define BOOT_COMMIT_MAGIC 0x42543031U
#define BOOT_RESET_COLD_MASK 0x0A000000U /* F446 BORRSTF | PORRSTF */
#define BOOT_RESET_WARM_MASK 0xF4000000U /* PIN/SFT/IWDG/WWDG/LPWR */
#define BOOT_RESET_FLAGS_MASK 0xFE000000U

/* All fields are u32, no pointer-sized members or compiler bitfields. */
typedef struct {
 uint32_t cfsr,hfsr,dfsr,afsr,mmfar,bfar,icsr,shcsr,ipsr,msp,psp,control;
} BootFault;
typedef struct {
 uint32_t schema,fw_version,build_id,boot_seq,update_seq;
 uint32_t raw_rcc_csr,outputs_idle,active,epoch,uptime_ms,fatal_code;
 BootFault fault;
 uint32_t crc32,commit;
} BootRetainedSlot;
typedef struct { BootRetainedSlot slot[2]; } BootStorage;
typedef struct { BootRetainedSlot current; uint32_t slot_index,ready; } BootContext;

uint32_t BootCore_Crc32(const void *data,size_t size);
int BootCore_Valid(const BootRetainedSlot *slot,uint32_t fw,uint32_t build);
int BootCore_Load(const volatile BootStorage *storage,uint32_t fw,uint32_t build,
                  BootRetainedSlot *latest,uint32_t *slot_index);
/* Cold/power reset or no known reset source NEVER trusts retained SRAM.
   Returns 1 only if a matching, committed warm record was accepted. */
uint32_t BootCore_Begin(BootContext *context,volatile BootStorage *storage,
                       uint32_t fw,uint32_t build,uint32_t csr,BootRetainedSlot *previous);
void BootCore_Safe(BootContext *context,volatile BootStorage *storage,uint32_t idle);
void BootCore_Motor(BootContext *context,volatile BootStorage *storage,
                    uint32_t active,uint32_t epoch,uint32_t uptime_ms);
void BootCore_Fatal(BootContext *context,volatile BootStorage *storage,
                    uint32_t code,const BootFault *fault,uint32_t outputs_idle);
#endif

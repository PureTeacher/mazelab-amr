#include "boot_core.h"
#include <string.h>

typedef char boot_slot_fixed_size[(sizeof(BootRetainedSlot)==100U)?1:-1];
typedef char boot_storage_fits[(sizeof(BootStorage)<=256U)?1:-1];

uint32_t BootCore_Crc32(const void *data,size_t size)
{
 const uint8_t *p=(const uint8_t *)data;uint32_t crc=0xFFFFFFFFU;unsigned bit;
 while(size--){crc^=*p++;for(bit=0;bit<8U;bit++)crc=(crc>>1)^((0U-(crc&1U))&0xEDB88320U);}
 return ~crc;
}
int BootCore_Valid(const BootRetainedSlot *slot,uint32_t fw,uint32_t build)
{
 return slot->commit==BOOT_COMMIT_MAGIC && slot->schema==BOOT_SCHEMA &&
        slot->fw_version==fw && slot->build_id==build && slot->boot_seq!=0U &&
        slot->crc32==BootCore_Crc32(slot,offsetof(BootRetainedSlot,crc32));
}
static void ReadSlot(const volatile BootRetainedSlot *from,BootRetainedSlot *to)
{
 const volatile uint8_t *src=(const volatile uint8_t *)from;uint8_t *dst=(uint8_t *)to;size_t i;
 for(i=0;i<sizeof(*to);i++)dst[i]=src[i];
}
int BootCore_Load(const volatile BootStorage *storage,uint32_t fw,uint32_t build,
                  BootRetainedSlot *latest,uint32_t *slot_index)
{
 BootRetainedSlot a,b;int va,vb;uint32_t distance;
 ReadSlot(&storage->slot[0],&a);ReadSlot(&storage->slot[1],&b);
 va=BootCore_Valid(&a,fw,build);vb=BootCore_Valid(&b,fw,build);
 if(!va&&!vb)return 0;
 distance=b.update_seq-a.update_seq;
 if(vb&&(!va||(distance!=0U&&distance<0x80000000U))){*latest=b;*slot_index=1U;}
 else {*latest=a;*slot_index=0U;}
 return 1;
}
static void Commit(BootContext *context,volatile BootStorage *storage)
{
 volatile BootRetainedSlot *target;const uint8_t *src;volatile uint8_t *dst;size_t i;
 uint32_t next=context->slot_index^1U;
 context->current.update_seq++;context->current.commit=BOOT_COMMIT_MAGIC;
 context->current.crc32=BootCore_Crc32(&context->current,offsetof(BootRetainedSlot,crc32));
 target=&storage->slot[next];target->commit=0U;
 src=(const uint8_t *)&context->current;dst=(volatile uint8_t *)target;
 for(i=0;i<offsetof(BootRetainedSlot,commit);i++)dst[i]=src[i];
 /* Publication is last. The other complete slot survives an interrupted write.
    The hardware wrapper issues a DSB before clearing RCC flags/returning. */
 target->commit=BOOT_COMMIT_MAGIC;context->slot_index=next;
}
uint32_t BootCore_Begin(BootContext *context,volatile BootStorage *storage,
                       uint32_t fw,uint32_t build,uint32_t csr,BootRetainedSlot *previous)
{
 uint32_t valid=0,index=0;
 memset(previous,0,sizeof(*previous));memset(context,0,sizeof(*context));
 if(!(csr&BOOT_RESET_COLD_MASK)&&(csr&BOOT_RESET_WARM_MASK))
  valid=(uint32_t)BootCore_Load(storage,fw,build,previous,&index);
 if(!valid){
  memset(previous,0,sizeof(*previous));
  storage->slot[0].commit=0U;storage->slot[1].commit=0U;
 }
 context->slot_index=valid?index:1U;
 context->current.schema=BOOT_SCHEMA;context->current.fw_version=fw;context->current.build_id=build;
 /* Saturate rather than falsely present a 32-bit wrap as a cold start. */
 context->current.boot_seq=valid?(previous->boot_seq==UINT32_MAX?UINT32_MAX:previous->boot_seq+1U):1U;
 context->current.update_seq=valid?previous->update_seq:0U;
 context->current.raw_rcc_csr=csr;
 /* No authorization, motor request, fatal or previous active state is restored. */
 context->ready=1U;Commit(context,storage);return valid;
}
void BootCore_Safe(BootContext *context,volatile BootStorage *storage,uint32_t idle)
{
 if(!context->ready)return;
 context->current.outputs_idle=idle?1U:0U;Commit(context,storage);
}
void BootCore_Motor(BootContext *context,volatile BootStorage *storage,
                    uint32_t active,uint32_t epoch,uint32_t uptime_ms)
{
 if(!context->ready||context->current.fatal_code)return;
 context->current.active=active?1U:0U;context->current.epoch=epoch;context->current.uptime_ms=uptime_ms;
 Commit(context,storage);
}
void BootCore_Fatal(BootContext *context,volatile BootStorage *storage,
                    uint32_t code,const BootFault *fault,uint32_t outputs_idle)
{
 if(!context->ready||context->current.fatal_code)return;
 context->current.fatal_code=code;context->current.fault=*fault;
 context->current.outputs_idle=outputs_idle?1U:0U;Commit(context,storage);
}

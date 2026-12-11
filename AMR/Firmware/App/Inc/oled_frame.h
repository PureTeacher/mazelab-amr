#ifndef W4_OLED_FRAME_H
#define W4_OLED_FRAME_H
#include <stdint.h>
#define OLED_WIDTH 128U
#define OLED_HEIGHT 64U
#define OLED_FRAME_BYTES 1024U
#define OLED_CHUNK_BYTES 32U
typedef struct {
 int32_t heading_mdeg,left_count,right_count;
 uint32_t imu_hz,imu_errors,bt_ok,frame,motor_active;
} OLED_Model;
void OLED_Render(uint8_t *frame,const OLED_Model *model,uint32_t test_pattern);
/* Each position command is sent before its data block, so no state is shared
   with another I2C slave. Buffer capacities are part of the checked interface. */
int OLED_Block(const uint8_t *frame,uint32_t block,uint8_t *position,uint32_t position_cap,
               uint8_t *data,uint32_t data_cap);
#endif

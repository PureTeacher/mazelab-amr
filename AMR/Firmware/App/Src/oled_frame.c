#include "oled_frame.h"
#include <string.h>

/* Five column glyphs, bit zero at the top. Only our short status alphabet. */
static const uint8_t digits[10][5]={
 {0x3e,0x51,0x49,0x45,0x3e},{0,0x42,0x7f,0x40,0},
 {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4b,0x31},
 {0x18,0x14,0x12,0x7f,0x10},{0x27,0x45,0x45,0x45,0x39},
 {0x3c,0x4a,0x49,0x49,0x30},{1,0x71,9,5,3},
 {0x36,0x49,0x49,0x49,0x36},{6,0x49,0x49,0x29,0x1e}};
static const uint8_t letters[26][5]={
 {0x7e,0x11,0x11,0x11,0x7e},{0x7f,0x49,0x49,0x49,0x36},
 {0x3e,0x41,0x41,0x41,0x22},{0x7f,0x41,0x41,0x22,0x1c},
 {0x7f,0x49,0x49,0x49,0x41},{0x7f,9,9,9,1},
 {0x3e,0x41,0x49,0x49,0x7a},{0x7f,8,8,8,0x7f},
 {0,0x41,0x7f,0x41,0},{0x20,0x40,0x41,0x3f,1},
 {0x7f,8,0x14,0x22,0x41},{0x7f,0x40,0x40,0x40,0x40},
 {0x7f,2,0x0c,2,0x7f},{0x7f,4,8,0x10,0x7f},
 {0x3e,0x41,0x41,0x41,0x3e},{0x7f,9,9,9,6},
 {0x3e,0x41,0x51,0x21,0x5e},{0x7f,9,0x19,0x29,0x46},
 {0x46,0x49,0x49,0x49,0x31},{1,1,0x7f,1,1},
 {0x3f,0x40,0x40,0x40,0x3f},{0x1f,0x20,0x40,0x20,0x1f},
 {0x3f,0x40,0x38,0x40,0x3f},{0x63,0x14,8,0x14,0x63},
 {7,8,0x70,8,7},{0x61,0x51,0x49,0x45,0x43}};
static void Pixel(uint8_t *f,uint32_t x,uint32_t y){if(x<128U&&y<64U)f[(y/8U)*128U+x]|=(uint8_t)(1U<<(y%8U));}
static void Text(uint8_t *f,uint32_t x,uint32_t y,const char *s){
 uint32_t i,j;uint8_t v;const uint8_t *g;
 while(*s&&x+5U<128U){
  g=0;if(*s>='0'&&*s<='9')g=digits[*s-'0'];else if(*s>='A'&&*s<='Z')g=letters[*s-'A'];
  for(i=0;i<5;i++){v=g?g[i]:(*s=='-'?8U:(*s==':'&&i==2U?0x24U:0U));for(j=0;j<7;j++)if(v&(1U<<j))Pixel(f,x+i,y+j);}
  x+=6U;s++;
 }
}
static void Number(uint8_t *f,uint32_t x,uint32_t y,int32_t n){
 char s[12];uint32_t u=n<0?0U-(uint32_t)n:(uint32_t)n,i=sizeof(s)-1U;
 s[i]=0;do{s[--i]=(char)('0'+u%10U);u/=10U;}while(u&&i>1U);
 if(n<0)s[--i]='-';Text(f,x,y,s+i);
}
void OLED_Render(uint8_t *f,const OLED_Model *m,uint32_t test){
 uint32_t x,y;memset(f,0,OLED_FRAME_BYTES);
 for(x=0;x<128U;x++){Pixel(f,x,0);Pixel(f,x,63);}
 for(y=0;y<64U;y++){Pixel(f,0,y);Pixel(f,127,y);}
 if(test && !m->motor_active){
  Text(f,4,4,"TL");Text(f,110,4,"TR");Text(f,4,53,"BL");Text(f,110,53,"BR");
  Text(f,28,17,"OLED TEST");Text(f,40,29,"128X64");Text(f,22,41,"F");Number(f,34,41,(int32_t)(m->frame%100000U));
 }else{
  Text(f,4,3,m->motor_active?"W4 MOTOR TEST":"W4 MOTOR OFF");Text(f,4,13,"IMU");Number(f,28,13,(int32_t)m->imu_hz);Text(f,52,13,"HZ");
  Text(f,4,23,"YAW");Number(f,28,23,m->heading_mdeg/1000);
  Text(f,4,33,"L");Number(f,16,33,m->left_count);Text(f,68,33,"R");Number(f,80,33,m->right_count);
  Text(f,4,43,"BT");Number(f,22,43,(int32_t)m->bt_ok);Text(f,40,43,"ERR");Number(f,64,43,(int32_t)m->imu_errors);
  Text(f,4,53,"F");Number(f,16,53,(int32_t)(m->frame%100000U));
 }
}
int OLED_Block(const uint8_t *f,uint32_t block,uint8_t *p,uint32_t pc,uint8_t *d,uint32_t dc){
 uint32_t offset=block*OLED_CHUNK_BYTES,column;
 if(!f||!p||!d||block>=OLED_FRAME_BYTES/OLED_CHUNK_BYTES||pc<4U||dc<OLED_CHUNK_BYTES+1U)return 0;
 column=offset%128U;p[0]=0;p[1]=(uint8_t)(0xb0U+offset/128U);p[2]=(uint8_t)(column&15U);p[3]=(uint8_t)(0x10U|(column>>4));
 d[0]=0x40;memcpy(d+1,f+offset,OLED_CHUNK_BYTES);return 1;
}

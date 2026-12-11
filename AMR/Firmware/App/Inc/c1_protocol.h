#ifndef C1_PROTOCOL_H
#define C1_PROTOCOL_H
#include <stdint.h>
/* Integer form of the verified teacher rplidarc1/wire.py::standard.
   Angle Q6 and distance Q2 retain the exact wire precision. */
static uint16_t C1_AngleQ6(const uint8_t *b)
{ return (uint16_t)(((uint16_t)b[2] << 7) | (b[1] >> 1)); }
static uint16_t C1_DistanceQ2(const uint8_t *b)
{ return (uint16_t)((uint16_t)b[3] | ((uint16_t)b[4] << 8)); }
static int C1_StandardValid(const uint8_t *b)
{
    return (b[0] & 1U) != ((b[0] >> 1) & 1U) &&
           (b[1] & 1U) && C1_AngleQ6(b) < 360U * 64U;
}
#endif

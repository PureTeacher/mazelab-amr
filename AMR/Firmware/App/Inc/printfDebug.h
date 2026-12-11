#ifndef BLUETOOTH_LINK_H
#define BLUETOOTH_LINK_H
#include <stdint.h>
void Bluetooth_Init(void);
void Bluetooth_Service(void);
uint32_t Bluetooth_ServiceDelay(void);
void Bluetooth_RxService(void);
void Bluetooth_RxISR(void);
void Bluetooth_TxISR(void);
void Bluetooth_ErrorISR(void);
void Bluetooth_Retry(void);
#endif

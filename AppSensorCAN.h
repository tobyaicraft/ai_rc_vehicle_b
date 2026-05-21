/**********************************************************************************************************************
 * \file AppSensorCAN.h
 * \brief Comm ECU (B) -- UART/CAN bridge interface
 *
 * TX (UART->CAN): DRIVE_CMD(0x100), MODE_CMD(0x300), EMERGENCY(0x400), CMD_FWD(0x500)
 * RX (CAN->UART): SENSOR_DATA(0x200), IMU_DATA(0x201), DRIVE_STATUS(0x101),
 *                  RESP_ACK(0x501), RESP_NACK(0x502), CAL_DATA(0x503)
 *********************************************************************************************************************/
#ifndef APPSENSORCAN_H
#define APPSENSORCAN_H

#include "Ifx_Types.h"

void AppSensorCAN_Init(void);
void AppSensorCAN_Update(void);         /* 10ms: CAN RX -> process telemetry */
void AppSensorCAN_SendDriveCmd(uint8 dir, uint8 speed);
void AppSensorCAN_SendMode(uint8 mode);
void AppSensorCAN_SendEmergency(uint8 reason);
void AppSensorCAN_ForwardCmd(uint8 cmd, const uint8 *payload, uint8 payloadLen);

#endif /* APPSENSORCAN_H */

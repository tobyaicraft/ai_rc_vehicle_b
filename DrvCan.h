/**********************************************************************************************************************
 * \file DrvCan.h
 * \brief MultiCAN Node0 — Comm ECU (B)
 *********************************************************************************************************************/
#ifndef DRVCAN_H
#define DRVCAN_H

#include "Ifx_Types.h"

#define DRVCAN_RX_PRIORITY  10

#define CAN_BAUDRATE    500000u
#define CAN_MSG_ID      0x100u

/* CAN Message IDs */
#define CAN_ID_DRIVE_CMD      0x100u
#define CAN_ID_DRIVE_STATUS   0x101u
#define CAN_ID_SENSOR_DATA    0x200u
#define CAN_ID_IMU_DATA       0x201u
#define CAN_ID_MODE_CMD       0x300u
#define CAN_ID_EMERGENCY      0x400u
#define CAN_ID_CMD_FWD        0x500u
#define CAN_ID_RESP_ACK       0x501u
#define CAN_ID_RESP_NACK      0x502u
#define CAN_ID_CAL_DATA       0x503u

typedef struct
{
    uint32 id;
    uint8  dlc;
    uint8  data[8];
} CanMsg_t;

void    DrvCan_Init(void);
void    DrvCan_SendMsg(uint32 id, uint32 dataLow, uint32 dataHigh);
boolean DrvCan_Receive(CanMsg_t *msg);

#endif /* DRVCAN_H */

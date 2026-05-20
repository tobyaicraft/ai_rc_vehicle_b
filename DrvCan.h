/**********************************************************************************************************************
 * \file DrvCan.h
 * \brief MultiCAN 드라이버 (TC237 Node 0)
 *
 * CAN 메시지 ID:
 *   0x100  DRIVE_CMD    : Sensor ECU → Drive ECU  (수신)
 *   0x101  DRIVE_STATUS : Drive ECU → Sensor ECU  (송신)
 *   0x300  MODE_CMD     : Sensor ECU → Drive ECU  (수신)
 *   0x400  EMERGENCY    : 모두 → Drive ECU         (수신)
 *********************************************************************************************************************/
#ifndef DRVCAN_H
#define DRVCAN_H

#include "Ifx_Types.h"

/* CAN Message IDs */
#define CAN_ID_DRIVE_CMD      0x100u
#define CAN_ID_DRIVE_STATUS   0x101u
#define CAN_ID_SENSOR_DATA    0x200u
#define CAN_ID_MODE_CMD       0x300u
#define CAN_ID_EMERGENCY      0x400u

/* DRIVE_CMD Byte[0] — Direction */
#define CAN_DIR_STOP          0u
#define CAN_DIR_FORWARD       1u
#define CAN_DIR_BACKWARD      2u
#define CAN_DIR_TURN_LEFT     3u
#define CAN_DIR_TURN_RIGHT    4u
#define CAN_DIR_TURN90_L      5u
#define CAN_DIR_TURN90_R      6u
#define CAN_DIR_YAW_ZERO      7u

typedef struct
{
    uint32 id;
    uint8  dlc;
    uint8  data[8];
} CanMsg_t;

void    DrvCan_Init(void);
boolean DrvCan_Send(uint32 id, const uint8 *data, uint8 dlc);
boolean DrvCan_Receive(CanMsg_t *msg);

#endif /* DRVCAN_H */

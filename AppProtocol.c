/**********************************************************************************************************************
 * \file AppProtocol.c
 * \brief RC Vehicle UART packet protocol parser -- Comm ECU (B) bridge version
 *
 * Parses UART packets and forwards commands to Drive ECU (A) via CAN.
 * ACK/NACK responses come back from A via CAN, not generated locally.
 *********************************************************************************************************************/
#include "AppProtocol.h"
#include "AppSensorCAN.h"
#include "DrvGtmTimer.h"

/******************************************************************************/
/*                           Types                                            */
/******************************************************************************/
typedef enum
{
    PS_WAIT_STX = 0,
    PS_WAIT_LEN,
    PS_WAIT_CMD,
    PS_WAIT_PAYLOAD,
    PS_WAIT_CHK,
    PS_WAIT_ETX
} ParseState;

typedef struct
{
    ParseState state;
    uint8      len;
    uint8      cmd;
    uint8      payload[PROTO_MAX_PAYLOAD];
    uint8      payloadLen;
    uint8      payloadIdx;
    uint8      chkRecv;
} Parser;

/******************************************************************************/
/*                           Module Variables                                 */
/******************************************************************************/
static Parser s_parser[2];

volatile uint8 g_vehicleMode = VEHICLE_MODE_MANUAL;
uint32         g_lastMoveTime = 0u;

/******************************************************************************/
/*                           Static Functions                                 */
/******************************************************************************/
static void dispatchPacket(const Parser *p, uint8 ch)
{
    uint8 chkCalc = p->cmd;
    uint8 i;

    (void)ch;   /* channel info not used -- ACK/NACK comes from A via CAN */

    for (i = 0u; i < p->payloadLen; i++)
        chkCalc ^= p->payload[i];

    if (chkCalc != p->chkRecv)
    {
        /* Checksum mismatch -- silently drop (no local NACK) */
        return;
    }

    switch (p->cmd)
    {
    case CMD_MOVE:
        if (p->payloadLen == 2u)
        {
            uint8 dir   = p->payload[0];
            uint8 speed = p->payload[1];
            if (dir   > DIR_YAW_ZERO) dir   = DIR_STOP;
            if (speed > 100u)      speed = 100u;
            AppSensorCAN_SendDriveCmd(dir, speed);
            g_lastMoveTime = g_1ms_counter;
        }
        break;

    case CMD_MODE:
        if (p->payloadLen == 1u)
        {
            uint8 mode = p->payload[0];
            if (mode <= VEHICLE_MODE_TEST)
                g_vehicleMode = mode;
            AppSensorCAN_SendMode(p->payload[0]);
        }
        break;

    case CMD_PING:
        if (p->payloadLen == 0u)
        {
            AppSensorCAN_ForwardCmd(CMD_PING, NULL, 0u);
        }
        break;

    case CMD_CAL_BAT:
    case CMD_CAL_SAVE:
    case CMD_CAL_LOAD:
    case CMD_CAL_DUTY:
    case CMD_CAL_TURN:
    case CMD_CAL_QUERY:
    case CMD_CAL_ERASE:
        /* Forward all calibration commands to A */
        AppSensorCAN_ForwardCmd(p->cmd, p->payload, p->payloadLen);
        break;

    case CMD_RESET:
        if (p->payloadLen == 0u)
        {
            AppSensorCAN_ForwardCmd(CMD_RESET, NULL, 0u);
        }
        break;

    default:
        break;
    }
}

/******************************************************************************/
/*                           Public API                                       */
/******************************************************************************/
void AppProtocol_Init(void)
{
    uint8 i;
    for (i = 0u; i < 2u; i++)
    {
        s_parser[i].state      = PS_WAIT_STX;
        s_parser[i].len        = 0u;
        s_parser[i].cmd        = 0u;
        s_parser[i].payloadLen = 0u;
        s_parser[i].payloadIdx = 0u;
        s_parser[i].chkRecv    = 0u;
    }
    g_vehicleMode  = VEHICLE_MODE_MANUAL;
    g_lastMoveTime = 0u;
}

void AppProtocol_Feed(uint8 byte, uint8 ch)
{
    Parser *p = &s_parser[ch];

    switch (p->state)
    {
    case PS_WAIT_STX:
        if (byte == PROTO_STX)
            p->state = PS_WAIT_LEN;
        break;

    case PS_WAIT_LEN:
        if (byte == 0u || byte > (PROTO_MAX_PAYLOAD + 1u))
        {
            p->state = PS_WAIT_STX;
        }
        else
        {
            p->len        = byte;
            p->payloadLen = byte - 1u;
            p->payloadIdx = 0u;
            p->state      = PS_WAIT_CMD;
        }
        break;

    case PS_WAIT_CMD:
        p->cmd   = byte;
        p->state = (p->payloadLen == 0u) ? PS_WAIT_CHK : PS_WAIT_PAYLOAD;
        break;

    case PS_WAIT_PAYLOAD:
        p->payload[p->payloadIdx++] = byte;
        if (p->payloadIdx >= p->payloadLen)
            p->state = PS_WAIT_CHK;
        break;

    case PS_WAIT_CHK:
        p->chkRecv = byte;
        p->state   = PS_WAIT_ETX;
        break;

    case PS_WAIT_ETX:
        if (byte == PROTO_ETX)
            dispatchPacket(p, ch);
        p->state = PS_WAIT_STX;
        break;

    default:
        p->state = PS_WAIT_STX;
        break;
    }
}

/**********************************************************************************************************************
 * \file AppSensorCAN.c
 * \brief Comm ECU (B) — UART/CAN bridge
 *********************************************************************************************************************/
#include "AppSensorCAN.h"
#include "DrvCan.h"
#include "DrvUart.h"
#include "DrvUart1.h"
#include "AppProtocol.h"

static uint16 s_batMv = 0u;

static void sendBothUarts(const char *str)
{
    DrvUart_SendString(str);
    DrvUart1_SendString(str);
}

static void sendBothBytes(uint8 b)
{
    DrvUart_SendByte(b);
    DrvUart1_SendByte(b);
}

static void Uint16ToStr(uint16 val, char *buf)
{
    char tmp[6];
    int i = 0;
    int j;
    if (val == 0u) { buf[0] = '0'; buf[1] = '\0'; return; }
    while (val > 0u) { tmp[i++] = '0' + (char)(val % 10u); val /= 10u; }
    for (j = 0; j < i; j++) buf[j] = tmp[i - 1 - j];
    buf[j] = '\0';
}

static void Sint16ToDecimalStr(sint16 val, char *buf)
{
    uint16 absVal;
    uint16 intPart;
    uint16 fracPart;

    buf[0] = (val < 0) ? '-' : '+';
    absVal = (val < 0) ? (uint16)(-(sint32)val) : (uint16)val;
    intPart  = absVal / 10u;
    fracPart = absVal % 10u;
    buf[1] = '0' + (char)(intPart / 100u);
    buf[2] = '0' + (char)((intPart / 10u) % 10u);
    buf[3] = '0' + (char)(intPart % 10u);
    buf[4] = '.';
    buf[5] = '0' + (char)fracPart;
    buf[6] = '\0';
}

/* ===== CAN TX (UART → CAN) ===== */

void AppSensorCAN_Init(void)
{
    s_batMv = 0u;
}

void AppSensorCAN_SendDriveCmd(uint8 dir, uint8 speed)
{
    uint32 lo = (uint32)dir | ((uint32)speed << 8);
    DrvCan_SendMsg(CAN_ID_DRIVE_CMD, lo, 0u);
}

void AppSensorCAN_SendMode(uint8 mode)
{
    DrvCan_SendMsg(CAN_ID_MODE_CMD, (uint32)mode, 0u);
}

void AppSensorCAN_SendEmergency(uint8 reason)
{
    DrvCan_SendMsg(CAN_ID_EMERGENCY, (uint32)reason, 0u);
}

void AppSensorCAN_ForwardCmd(uint8 cmd, const uint8 *payload, uint8 payloadLen)
{
    uint32 lo = 0u;
    uint32 hi = 0u;
    uint8 d[8] = {0,0,0,0,0,0,0,0};
    uint8 i;

    d[0] = cmd;
    for (i = 0u; i < payloadLen && i < 7u; i++)
        d[1u + i] = payload[i];

    lo = (uint32)d[0] | ((uint32)d[1]<<8) | ((uint32)d[2]<<16) | ((uint32)d[3]<<24);
    hi = (uint32)d[4] | ((uint32)d[5]<<8) | ((uint32)d[6]<<16) | ((uint32)d[7]<<24);
    DrvCan_SendMsg(CAN_ID_CMD_FWD, lo, hi);
}

/* ===== CAN RX (CAN → UART) ===== */

void AppSensorCAN_Update(void)
{
    CanMsg_t msg;
    char str[8];

    while (DrvCan_Receive(&msg))
    {
        switch (msg.id)
        {
        case CAN_ID_SENSOR_DATA:
        {
            uint16 irL = ((uint16)msg.data[0] << 8) | (uint16)msg.data[1];
            uint16 irR = ((uint16)msg.data[2] << 8) | (uint16)msg.data[3];
            uint16 us  = ((uint16)msg.data[4] << 8) | (uint16)msg.data[5];
            uint8  obs = msg.data[6];

            sendBothUarts("L:");  Uint16ToStr(irL, str);          sendBothUarts(str);
            sendBothUarts(",R:"); Uint16ToStr(irR, str);          sendBothUarts(str);
            sendBothUarts(",U:"); Uint16ToStr(us, str);           sendBothUarts(str);
            sendBothUarts(",B:"); Uint16ToStr(s_batMv, str);      sendBothUarts(str);
            sendBothUarts(",O:"); Uint16ToStr((uint16)obs, str);  sendBothUarts(str);
            sendBothUarts("\r\n");
            break;
        }
        case CAN_ID_IMU_DATA:
        {
            sint16 roll  = (sint16)(((uint16)msg.data[0] << 8) | (uint16)msg.data[1]);
            sint16 pitch = (sint16)(((uint16)msg.data[2] << 8) | (uint16)msg.data[3]);
            sint16 yaw   = (sint16)(((uint16)msg.data[4] << 8) | (uint16)msg.data[5]);
            char dec[8];

            sendBothUarts("R:");  Sint16ToDecimalStr(roll, dec);  sendBothUarts(dec);
            sendBothUarts(",P:"); Sint16ToDecimalStr(pitch, dec); sendBothUarts(dec);
            sendBothUarts(",Y:"); Sint16ToDecimalStr(yaw, dec);   sendBothUarts(dec);
            sendBothUarts("\r\n");
            break;
        }
        case CAN_ID_DRIVE_STATUS:
            s_batMv = ((uint16)msg.data[5] << 8) | (uint16)msg.data[6];
            break;
        case CAN_ID_RESP_ACK:
        {
            uint8 origCmd = msg.data[0];
            uint8 chk = CMD_ACK ^ origCmd;
            sendBothBytes(PROTO_STX); sendBothBytes(2u);
            sendBothBytes(CMD_ACK);   sendBothBytes(origCmd);
            sendBothBytes(chk);       sendBothBytes(PROTO_ETX);
            break;
        }
        case CAN_ID_RESP_NACK:
        {
            uint8 errCode = msg.data[0];
            uint8 chk = CMD_NACK ^ errCode;
            sendBothBytes(PROTO_STX); sendBothBytes(2u);
            sendBothBytes(CMD_NACK);  sendBothBytes(errCode);
            sendBothBytes(chk);       sendBothBytes(PROTO_ETX);
            break;
        }
        case CAN_ID_CAL_DATA:
        {
            uint16 batMul = ((uint16)msg.data[6] << 8) | (uint16)msg.data[7];
            sendBothUarts("CAL:");
            Uint16ToStr((uint16)msg.data[0], str); sendBothUarts(str); sendBothUarts(",");
            Uint16ToStr((uint16)msg.data[1], str); sendBothUarts(str); sendBothUarts(",");
            Uint16ToStr((uint16)msg.data[2], str); sendBothUarts(str); sendBothUarts(",");
            Uint16ToStr((uint16)msg.data[3], str); sendBothUarts(str); sendBothUarts(",");
            Uint16ToStr((uint16)msg.data[4], str); sendBothUarts(str); sendBothUarts(",");
            Uint16ToStr((uint16)msg.data[5], str); sendBothUarts(str); sendBothUarts(",");
            Uint16ToStr(batMul, str);               sendBothUarts(str);
            sendBothUarts("\r\n");
            break;
        }
        default:
            break;
        }
    }
}

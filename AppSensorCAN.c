/**********************************************************************************************************************
 * \file AppSensorCAN.c
 * \brief Sensor ECU CAN 처리
 *
 * AppAutonomous / AppProtocol 의 명령(g_vehicleCmd, g_vehicleMode)을
 * CAN DRIVE_CMD(0x100) 메시지로 변환해 Drive ECU에 전송.
 *
 * 전송 주기: 50ms (AppTask_10ms 5회마다)
 * SENSOR_DATA(0x200): 100ms
 *********************************************************************************************************************/
#include "AppSensorCAN.h"
#include "DrvCan.h"
#include "AppVehicle.h"      /* g_vehicleCmd, g_vehicleSpeed, g_vehicleMode */
#include "AppProtocol.h"
#include "DrvSensorFusion.h"
#include "DrvMpu9250.h"
#include "DrvGtmTimer.h"

/******************************************************************************/
/*                           Module Variables                                 */
/******************************************************************************/
static uint32 s_sendCounter = 0u;   /* 10ms tick 카운터 → 50ms 분주 */

/******************************************************************************/
/*                           Static Helpers                                   */
/******************************************************************************/
/* g_vehicleCmd(VehicleCommand) → CAN_DIR 변환 */
static uint8 toCandDir(uint8 cmd)
{
    switch (cmd)
    {
    case VEHICLE_FORWARD:   return CAN_DIR_FORWARD;
    case VEHICLE_REVERSE:   return CAN_DIR_BACKWARD;
    case VEHICLE_SPIN_L:    return CAN_DIR_TURN_LEFT;
    case VEHICLE_SPIN_R:    return CAN_DIR_TURN_RIGHT;
    case VEHICLE_TURN90_L:  return CAN_DIR_TURN90_L;
    case VEHICLE_TURN90_R:  return CAN_DIR_TURN90_R;
    case VEHICLE_YAW_ZERO:  return CAN_DIR_YAW_ZERO;
    default:                return CAN_DIR_STOP;
    }
}

static void sendDriveCmd(void)
{
    uint8 data[4];
    data[0] = toCandDir(g_vehicleCmd);
    data[1] = (uint8)g_vehicleSpeed;
    data[2] = 0u;   /* DIRECT_DUTY 미사용 */
    data[3] = 0u;
    DrvCan_Send(CAN_ID_DRIVE_CMD, data, 4u);
}

static void sendSensorData(void)
{
    uint16 front = DrvSensorFusion_GetUltrasonic();
    uint16 left  = DrvSensorFusion_GetIrLeft();
    uint16 right = DrvSensorFusion_GetIrRight();
    sint16 yaw   = (sint16)(DrvMpu9250_GetYaw() * 10.0f);  /* deci-degree */

    uint8 data[8];
    data[0] = (uint8)((front >> 8) & 0xFFu);
    data[1] = (uint8)(front & 0xFFu);
    data[2] = (uint8)((left  >> 8) & 0xFFu);
    data[3] = (uint8)(left  & 0xFFu);
    data[4] = (uint8)((right >> 8) & 0xFFu);
    data[5] = (uint8)(right & 0xFFu);
    data[6] = (uint8)(((uint16)yaw >> 8) & 0xFFu);
    data[7] = (uint8)((uint16)yaw & 0xFFu);

    DrvCan_Send(CAN_ID_SENSOR_DATA, data, 8u);
}

/******************************************************************************/
/*                           Public API                                       */
/******************************************************************************/
void AppSensorCAN_Init(void)
{
    s_sendCounter = 0u;
}

void AppSensorCAN_Update(void)
{
    CanMsg_t msg;

    /* DRIVE_STATUS 수신 처리 (필요 시 활용) */
    while (DrvCan_Receive(&msg))
    {
        /* 현재는 수신만 — 향후 Drive ECU 배터리/상태 표시에 활용 가능 */
        (void)msg;
    }

    /* 50ms마다 DRIVE_CMD 송신 (10ms task × 5) */
    s_sendCounter++;
    if (s_sendCounter >= 5u)
    {
        s_sendCounter = 0u;
        sendDriveCmd();
    }
}

void AppSensorCAN_Send100ms(void)
{
    sendSensorData();
}

void AppSensorCAN_SendMode(uint8 mode)
{
    uint8 data[1];
    data[0] = mode;
    DrvCan_Send(CAN_ID_MODE_CMD, data, 1u);
}

void AppSensorCAN_SendEmergency(uint8 reason)
{
    uint8 data[1];
    data[0] = reason;
    DrvCan_Send(CAN_ID_EMERGENCY, data, 1u);
}

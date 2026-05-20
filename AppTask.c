/**********************************************************************************************************************
 * \file AppTask.c
 * \brief Sensor ECU 태스크
 *
 * Task_1ms  : UART 수신 → AppProtocol 공급 (HC-12 + HM-10 BLE)
 * Task_10ms : 센서 융합 + 모드 분기 + 자율주행 + CAN DRIVE_CMD 송신
 * Task_100ms: LED + UART 텔레메트리 + IMU 출력 + CAN SENSOR_DATA 송신 + 부저
 *********************************************************************************************************************/
#include "AppTask.h"
#include "DrvDio.h"
#include "DrvUart.h"
#include "DrvUart1.h"
#include "DrvAdc.h"
#include "DrvUltrasonic.h"
#include "DrvMpu9250.h"
#include "DrvGtmTimer.h"
#include "DrvBuzzer.h"
#include "DrvSensorFusion.h"
#include "AppVehicle.h"
#include "AppProtocol.h"
#include "AppObstacle.h"
#include "AppAutonomous.h"
#include "AppSensorCAN.h"

/******************************************************************************/
/*                           Configuration                                    */
/******************************************************************************/
#define MOVE_TIMEOUT_MS    200u
#define BAT_LOW_THRESHOLD  6800u
#define TEST_YAW_TRIGGER   15.0f

static const uint16 s_lowBatMelody[] = {
    659, 659, 0, 659, 0, 523, 659, 0,
    784, 0, 0, 0, 392, 0, 0, 0,
    523, 0, 0, 392, 0, 0, 330, 0,
    0, 440, 0, 494, 0, 466, 440, 0,
    392, 659, 0, 784, 880, 0, 698, 784,
    0, 659, 0, 523, 587, 494, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0
};
#define MELODY_LEN  (sizeof(s_lowBatMelody) / sizeof(s_lowBatMelody[0]))

static uint8 s_melodyIdx = 0u;

/******************************************************************************/
/*                           Helper                                           */
/******************************************************************************/
static void Uint16ToStr(uint16 val, char *buf)
{
    char tmp[6]; int i = 0;
    if (val == 0u) { buf[0]='0'; buf[1]='\0'; return; }
    while (val > 0u) { tmp[i++] = '0' + (char)(val % 10u); val /= 10u; }
    int j;
    for (j = 0; j < i; j++) buf[j] = tmp[i-1-j];
    buf[j] = '\0';
}

/******************************************************************************/
/*                           Task Functions                                   */
/******************************************************************************/
void AppTask_1ms(void)
{
    uint8 rxByte;

    while (DrvUart_ReceiveByte(&rxByte))
        AppProtocol_Feed(rxByte, 0u);

    while (DrvUart1_ReceiveByte(&rxByte))
        AppProtocol_Feed(rxByte, 1u);
}

void AppTask_10ms(void)
{
    static uint8 s_prevMode = VEHICLE_MODE_MANUAL;

    DrvUltrasonic_Trigger();
    DrvSensorFusion_Update();

    /* 모드 전환 감지 */
    if (g_vehicleMode == VEHICLE_MODE_AUTO && s_prevMode != VEHICLE_MODE_AUTO)
        AppAutonomous_Start();
    else if (g_vehicleMode != VEHICLE_MODE_AUTO && s_prevMode == VEHICLE_MODE_AUTO)
        AppAutonomous_Stop();

    if (g_vehicleMode == VEHICLE_MODE_TEST)
    {
        if (!AppVehicle_IsTurning())
        {
            float32 yaw    = DrvMpu9250_GetYaw();
            float32 absYaw = (yaw < 0.0f) ? -yaw : yaw;
            g_vehicleCmd   = (absYaw > TEST_YAW_TRIGGER) ? VEHICLE_YAW_ZERO
                                                          : VEHICLE_FORWARD;
        }
    }
    else if (g_vehicleMode == VEHICLE_MODE_AUTO)
    {
        AppAutonomous_Update();
    }
    else if (g_vehicleMode == VEHICLE_MODE_MANUAL ||
             g_vehicleMode == VEHICLE_MODE_CALIB)
    {
        if ((g_1ms_counter - g_lastMoveTime) > MOVE_TIMEOUT_MS)
            g_vehicleCmd = VEHICLE_STOP;
    }

    s_prevMode = g_vehicleMode;

    /* Yaw 추적 상태머신 (모터 없이 완료 판단만) */
    AppVehicle_Update();

    /* CAN DRIVE_CMD 송신 (내부 50ms 분주) */
    AppSensorCAN_Update();

    DrvMpu9250_ReadSensors();
}

void AppTask_100ms(void)
{
    DrvDio_ToggleLed0();

    uint16 irLeft  = DrvSensorFusion_GetIrLeft();
    uint16 irRight = DrvSensorFusion_GetIrRight();
    uint16 usDist  = DrvSensorFusion_GetUltrasonic();
    uint16 batMv   = DrvAdc_GetBatteryMv();
    uint8  obstacle = (uint8)AppObstacle_Detect();
    char   str[8];

    DrvUart_SendString("L:"); Uint16ToStr(irLeft,  str); DrvUart_SendString(str);
    DrvUart_SendString(",R:"); Uint16ToStr(irRight, str); DrvUart_SendString(str);
    DrvUart_SendString(",U:"); Uint16ToStr(usDist,  str); DrvUart_SendString(str);
    DrvUart_SendString(",B:"); Uint16ToStr(batMv,   str); DrvUart_SendString(str);
    DrvUart_SendString(",O:"); Uint16ToStr((uint16)obstacle, str); DrvUart_SendString(str);
    DrvUart_SendString("\r\n");

    DrvMpu9250_SendUart();

    /* CAN SENSOR_DATA 송신 */
    AppSensorCAN_Send100ms();

    /* 저전압 경고 멜로디 */
    if ((batMv > 0u) && (batMv < BAT_LOW_THRESHOLD))
    {
        uint16 note = s_lowBatMelody[s_melodyIdx];
        if (note > 0u) DrvBuzzer_PlayNote(note);
        else           DrvBuzzer_Off();
        s_melodyIdx++;
        if (s_melodyIdx >= MELODY_LEN) s_melodyIdx = 0u;
    }
    else
    {
        DrvBuzzer_Off();
        s_melodyIdx = 0u;
    }
}

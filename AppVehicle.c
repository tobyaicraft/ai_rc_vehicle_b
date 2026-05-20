/**********************************************************************************************************************
 * \file AppVehicle.c
 * \brief Sensor ECU — 차량 상태 추적 전용 (모터 출력 없음)
 *
 * - DrvMpu9250 Yaw를 이용해 TURN90/YAW_ZERO 완료를 판단
 * - 완료 시 g_vehicleCmd = VEHICLE_STOP (AppAutonomous가 다음 상태로 진행)
 * - 모터 출력 없음 — 실제 구동은 CAN DRIVE_CMD로 Drive ECU가 담당
 *********************************************************************************************************************/
#include "AppVehicle.h"
#include "DrvMpu9250.h"

/******************************************************************************/
/*                           Configuration                                    */
/******************************************************************************/
#define TURN90_TARGET    90.0f
#define TURN90_MARGIN     3.0f
#define TURN90_TIMEOUT  300u     /* ×10ms = 3초 */

#define YAW_ZERO_MARGIN   5.0f
#define YAW_ZERO_TIMEOUT 500u    /* ×10ms = 5초 */

/******************************************************************************/
/*                           Global Variables                                 */
/******************************************************************************/
volatile uint8   g_vehicleCmd   = VEHICLE_STOP;
volatile float32 g_vehicleSpeed = 50.0f;
volatile uint8   g_vehicleMode  = 0u;

/******************************************************************************/
/*                           Turn State                                       */
/******************************************************************************/
static boolean s_turn90Active    = FALSE;
static sint8   s_turn90Dir       = 0;
static float32 s_turn90StartYaw  = 0.0f;
static uint16  s_turn90Counter   = 0u;

static boolean s_yawZeroActive   = FALSE;
static uint16  s_yawZeroCounter  = 0u;

/******************************************************************************/
/*                           Static Functions                                 */
/******************************************************************************/
static float32 yawDelta(float32 current, float32 start)
{
    float32 d = current - start;
    if (d >  180.0f) d -= 360.0f;
    if (d < -180.0f) d += 360.0f;
    return d;
}

/******************************************************************************/
/*                           Public API                                       */
/******************************************************************************/
void AppVehicle_Init(void)
{
    g_vehicleCmd    = VEHICLE_STOP;
    g_vehicleSpeed  = 50.0f;
    s_turn90Active  = FALSE;
    s_yawZeroActive = FALSE;
}

boolean AppVehicle_IsTurning(void)
{
    return s_turn90Active || s_yawZeroActive;
}

void AppVehicle_Update(void)
{
    /* ── 90도 회전 추적 ─────────────────────────────────── */
    if (s_turn90Active)
    {
        float32 delta    = yawDelta(DrvMpu9250_GetYaw(), s_turn90StartYaw);
        float32 absDelta = (delta < 0.0f) ? -delta : delta;

        s_turn90Counter++;

        if ((absDelta >= (TURN90_TARGET - TURN90_MARGIN)) ||
            (s_turn90Counter >= TURN90_TIMEOUT))
        {
            s_turn90Active = FALSE;
            g_vehicleCmd   = VEHICLE_STOP;  /* CAN으로 STOP 전달됨 */
        }
        return;
    }

    /* ── Yaw 0도 복귀 추적 ──────────────────────────────── */
    if (s_yawZeroActive)
    {
        float32 curYaw = DrvMpu9250_GetYaw();
        float32 absYaw = (curYaw < 0.0f) ? -curYaw : curYaw;

        s_yawZeroCounter++;

        if ((absYaw <= YAW_ZERO_MARGIN) ||
            (s_yawZeroCounter >= YAW_ZERO_TIMEOUT))
        {
            s_yawZeroActive = FALSE;
            g_vehicleCmd    = VEHICLE_STOP;
        }
        return;
    }

    /* ── 회전 시작 트리거 ───────────────────────────────── */
    if (g_vehicleCmd == VEHICLE_TURN90_L || g_vehicleCmd == VEHICLE_TURN90_R)
    {
        s_turn90Active   = TRUE;
        s_turn90Dir      = (g_vehicleCmd == VEHICLE_TURN90_R) ? 1 : -1;
        s_turn90StartYaw = DrvMpu9250_GetYaw();
        s_turn90Counter  = 0u;
        return;
    }

    if (g_vehicleCmd == VEHICLE_YAW_ZERO)
    {
        float32 curYaw = DrvMpu9250_GetYaw();
        float32 absYaw = (curYaw < 0.0f) ? -curYaw : curYaw;

        if (absYaw <= YAW_ZERO_MARGIN)
        {
            g_vehicleCmd = VEHICLE_STOP;
            return;
        }

        s_yawZeroActive  = TRUE;
        s_yawZeroCounter = 0u;
        return;
    }
}

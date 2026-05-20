/**********************************************************************************************************************
 * \file Cpu0_Main.c
 * \brief Sensor ECU (TC237_B) — 센서 + 자율주행 + CAN 송신
 *
 * 초기화 순서:
 *   DrvIntc → DrvDio → DrvGtmTimer → DrvUart → DrvUart1 → DrvAdc
 *   → DrvUltrasonic → DrvSpi → AppVehicle → AppProtocol
 *   → 인터럽트 Enable → DrvMpu9250 → DrvCan → AppSensorCAN → Scheduler loop
 *********************************************************************************************************************/
#include "Ifx_Types.h"
#include "IfxCpu.h"
#include "DrvIntc.h"
#include "DrvDio.h"
#include "DrvGtmTimer.h"
#include "DrvUart.h"
#include "DrvUart1.h"
#include "DrvAdc.h"
#include "DrvUltrasonic.h"
#include "DrvSpi.h"
#include "DrvMpu9250.h"
#include "DrvBuzzer.h"
#include "AppVehicle.h"
#include "AppProtocol.h"
#include "DrvCan.h"
#include "AppSensorCAN.h"
#include "Scheduler.h"

void core0_main(void)
{
    DrvIntc_Init();
    DrvDio_Init();
    DrvGtmTimer_Init();
    DrvBuzzer_Init();
    DrvUart_Init();          /* ASCLIN0 38400 — HC-12 (PC 텔레메트리) */
    DrvUart1_Init();         /* ASCLIN1 38400 — HM-10 BLE */
    DrvAdc_Init();           /* VADC — IR 센서 AN1/AN12, 배터리 AN0 */
    DrvUltrasonic_Init();    /* HC-SR04 Trig=P02.6, Echo=P02.7 */
    DrvSpi_Init();           /* QSPI3 — MPU-9250 */
    AppVehicle_Init();
    AppProtocol_Init();
    DrvCan_Init();           /* MultiCAN Node0 500kbps, P20.7/P20.8 */

    IfxCpu_enableInterrupts();

    DrvMpu9250_Init();       /* SPI ISR 필요 → 인터럽트 활성화 후 */

    AppSensorCAN_Init();

    DrvUart_SendString("=== Sensor ECU Ready (TC237_B) ===\r\n");
    DrvUart1_SendString("=== Sensor ECU Ready (BLE) ===\r\n");

    while (1)
    {
        Scheduler_Run();
    }
}

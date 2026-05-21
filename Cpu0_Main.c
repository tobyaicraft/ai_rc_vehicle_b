/**********************************************************************************************************************
 * \file Cpu0_Main.c
 * \brief Comm ECU (TC237_B) -- UART/CAN bridge
 *
 * Init order:
 *   DrvIntc -> DrvDio -> DrvGtmTimer -> DrvUart -> DrvUart1
 *   -> DrvCan -> AppProtocol -> AppSensorCAN -> Interrupts -> Scheduler
 *********************************************************************************************************************/
#include "Ifx_Types.h"
#include "IfxCpu.h"
#include "DrvIntc.h"
#include "DrvDio.h"
#include "DrvGtmTimer.h"
#include "DrvUart.h"
#include "DrvUart1.h"
#include "AppProtocol.h"
#include "DrvCan.h"
#include "AppSensorCAN.h"
#include "Scheduler.h"

void core0_main(void)
{
    DrvIntc_Init();
    DrvDio_Init();
    DrvGtmTimer_Init();
    DrvUart_Init();          /* ASCLIN0 38400 -- HC-12 (PC telemetry) */
    DrvUart1_Init();         /* ASCLIN1 38400 -- HM-10 BLE */
    DrvCan_Init();           /* MultiCAN Node0 500kbps, P20.7/P20.8 */
    AppProtocol_Init();
    AppSensorCAN_Init();

    IfxCpu_enableInterrupts();

    DrvUart_SendString("=== Comm ECU Ready (TC237_B) ===\r\n");
    DrvUart1_SendString("=== Comm ECU Ready (TC237_B) ===\r\n");

    while (1)
    {
        Scheduler_Run();
    }
}

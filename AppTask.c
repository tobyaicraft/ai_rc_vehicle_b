/**********************************************************************************************************************
 * \file AppTask.c
 * \brief Comm ECU (B) — UART/CAN bridge tasks
 *********************************************************************************************************************/
#include "AppTask.h"
#include "DrvDio.h"
#include "DrvUart.h"
#include "DrvUart1.h"
#include "AppProtocol.h"
#include "AppSensorCAN.h"

void AppTask_1ms(void)
{
    uint8 byte;

    while (DrvUart_ReceiveByte(&byte))
        AppProtocol_Feed(byte, 0u);

    while (DrvUart1_ReceiveByte(&byte))
        AppProtocol_Feed(byte, 1u);
}

void AppTask_10ms(void)
{
    AppSensorCAN_Update();
}

void AppTask_100ms(void)
{
    DrvDio_ToggleLed0();
}

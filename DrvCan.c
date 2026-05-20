/**********************************************************************************************************************
 * \file DrvCan.c
 * \brief MultiCAN 드라이버 (Sensor ECU — TC237 Node 0)
 *
 * 핀 맵 (CAN0):
 *   TX : P20.8  (IfxMultican_TXD0B_P20_8_OUT)
 *   RX : P20.7  (IfxMultican_RXD0B_P20_7_IN)
 *
 * Baud rate: 500 kbps
 * MO 구성:
 *   MO1 : TX  (송신 전용 — DRIVE_CMD/SENSOR_DATA/MODE_CMD/EMERGENCY)
 *   MO2 : RX  0x101 DRIVE_STATUS (수신)
 *********************************************************************************************************************/
#include "DrvCan.h"
#include "Multican/Can/IfxMultican_Can.h"
#include "_PinMap/IfxMultican_PinMap.h"

/******************************************************************************/
/*                           Module Variables                                 */
/******************************************************************************/
static IfxMultican_Can         s_can;
static IfxMultican_Can_Node    s_node;
static IfxMultican_Can_MsgObj  s_moTx;
static IfxMultican_Can_MsgObj  s_moRxDriveStatus;

/******************************************************************************/
/*                           Public API                                       */
/******************************************************************************/
void DrvCan_Init(void)
{
    IfxMultican_Can_Config canCfg;
    IfxMultican_Can_initModuleConfig(&canCfg, &MODULE_CAN);
    IfxMultican_Can_initModule(&s_can, &canCfg);

    IfxMultican_Can_Node_Config nodeCfg;
    IfxMultican_Can_Node_initConfig(&nodeCfg, &s_can);
    nodeCfg.nodeId    = IfxMultican_NodeId_0;
    nodeCfg.baudrate  = 500000u;
    nodeCfg.rxPin     = &IfxMultican_RXD0B_P20_7_IN;
    nodeCfg.rxPinMode = IfxPort_InputMode_pullUp;
    nodeCfg.txPin     = &IfxMultican_TXD0B_P20_8_OUT;
    nodeCfg.txPinMode = IfxPort_OutputMode_pushPull;
    IfxMultican_Can_Node_init(&s_node, &nodeCfg);

    /* TX MO (범용 — ID는 Send 호출 시 지정) */
    {
        IfxMultican_Can_MsgObj_Config cfg;
        IfxMultican_Can_MsgObj_initConfig(&cfg, &s_node);
        cfg.msgObjId    = 1u;
        cfg.messageId   = CAN_ID_DRIVE_CMD;
        cfg.messageMask = 0x7FFu;
        cfg.frame.dir   = IfxMultican_MsgObjDirection_transmit;
        cfg.frame.dlc   = IfxMultican_DataLengthCode_8;
        IfxMultican_Can_MsgObj_init(&s_moTx, &cfg);
    }

    /* RX MO — DRIVE_STATUS 0x101 */
    {
        IfxMultican_Can_MsgObj_Config cfg;
        IfxMultican_Can_MsgObj_initConfig(&cfg, &s_node);
        cfg.msgObjId    = 2u;
        cfg.messageId   = CAN_ID_DRIVE_STATUS;
        cfg.messageMask = 0x7FFu;
        cfg.frame.dir   = IfxMultican_MsgObjDirection_receive;
        cfg.frame.dlc   = IfxMultican_DataLengthCode_8;
        IfxMultican_Can_MsgObj_init(&s_moRxDriveStatus, &cfg);
    }
}

boolean DrvCan_Send(uint32 id, const uint8 *data, uint8 dlc)
{
    IfxMultican_Message txMsg;
    uint32 dataLow  = 0u;
    uint32 dataHigh = 0u;
    uint8  i;

    for (i = 0u; i < dlc && i < 4u; i++)
        dataLow  |= ((uint32)data[i] << (i * 8u));
    for (i = 4u; i < dlc && i < 8u; i++)
        dataHigh |= ((uint32)data[i] << ((i - 4u) * 8u));

    IfxMultican_Message_init(&txMsg, id, dataLow, dataHigh, (IfxMultican_DataLengthCode)dlc);
    return (IfxMultican_Can_MsgObj_sendMessage(&s_moTx, &txMsg) == IfxMultican_Status_ok)
           ? TRUE : FALSE;
}

boolean DrvCan_Receive(CanMsg_t *msg)
{
    if (IfxMultican_Can_MsgObj_isRxPending(&s_moRxDriveStatus))
    {
        IfxMultican_Message rxMsg;
        if (IfxMultican_Can_MsgObj_readMessage(&s_moRxDriveStatus, &rxMsg) == IfxMultican_Status_ok)
        {
            uint8 j;
            msg->id  = CAN_ID_DRIVE_STATUS;
            msg->dlc = (uint8)rxMsg.lengthCode;
            for (j = 0u; j < 4u; j++)
                msg->data[j]      = (uint8)((rxMsg.data[0] >> (j * 8u)) & 0xFFu);
            for (j = 0u; j < 4u; j++)
                msg->data[j + 4u] = (uint8)((rxMsg.data[1] >> (j * 8u)) & 0xFFu);
            return TRUE;
        }
    }
    return FALSE;
}

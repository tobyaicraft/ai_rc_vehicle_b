/**********************************************************************************************************************
 * \file DrvCan.c
 * \brief MultiCAN Node0 — Comm ECU (B)
 *
 * 작동 확인된 예제 기반 확장
 * MO0 : TX
 * MO1 : RX 0x101 DRIVE_STATUS
 * MO2 : RX 0x200 SENSOR_DATA
 * MO3 : RX 0x201 IMU_DATA
 * MO4 : RX 0x501 RESP_ACK
 * MO5 : RX 0x502 RESP_NACK
 * MO6 : RX 0x503 CAL_DATA
 *********************************************************************************************************************/
#include "DrvCan.h"
#include "Multican/Can/IfxMultican_Can.h"
#include "_PinMap/IfxMultican_PinMap.h"

#define RX_MO_COUNT   6u
#define RX_QUEUE_SIZE 16u

/******************************************************************************/
/*                           Module Variables                                 */
/******************************************************************************/
static IfxMultican_Can        s_can;
static IfxMultican_Can_Node   s_node;
static IfxMultican_Can_MsgObj s_txMsgObj;
static IfxMultican_Can_MsgObj s_rxMo[RX_MO_COUNT];

static const uint32 s_rxIds[RX_MO_COUNT] = {
    CAN_ID_DRIVE_STATUS, CAN_ID_SENSOR_DATA, CAN_ID_IMU_DATA,
    CAN_ID_RESP_ACK,     CAN_ID_RESP_NACK,   CAN_ID_CAL_DATA
};

static volatile CanMsg_t s_rxQueue[RX_QUEUE_SIZE];
static volatile uint8    s_rxHead = 0u;
static volatile uint8    s_rxTail = 0u;

/******************************************************************************/
/*                           ISR (작동하는 예제 패턴)                           */
/******************************************************************************/
IFX_INTERRUPT(DrvCan_RxISR, 0, DRVCAN_RX_PRIORITY)
{
    IfxMultican_Message rxMsg;
    uint8 i;
    uint8 next;
    uint8 j;

    for (i = 0u; i < RX_MO_COUNT; i++)
    {
        if (IfxMultican_Can_MsgObj_isRxPending(&s_rxMo[i]))
        {
            IfxMultican_Can_MsgObj_readMessage(&s_rxMo[i], &rxMsg);
            next = (s_rxHead + 1u) % RX_QUEUE_SIZE;
            if (next != s_rxTail)
            {
                s_rxQueue[s_rxHead].id  = s_rxIds[i];
                s_rxQueue[s_rxHead].dlc = (uint8)rxMsg.lengthCode;
                for (j = 0u; j < 4u; j++)
                    s_rxQueue[s_rxHead].data[j]      = (uint8)((rxMsg.data[0] >> (j * 8u)) & 0xFFu);
                for (j = 0u; j < 4u; j++)
                    s_rxQueue[s_rxHead].data[j + 4u] = (uint8)((rxMsg.data[1] >> (j * 8u)) & 0xFFu);
                s_rxHead = next;
            }
        }
    }
}

/******************************************************************************/
/*                           Functions                                        */
/******************************************************************************/
void DrvCan_Init(void)
{
    uint8 i;

    /* ── CAN 모듈 + ISR (작동하는 예제와 동일) ── */
    IfxMultican_Can_Config canCfg;
    IfxMultican_Can_initModuleConfig(&canCfg, &MODULE_CAN);
    canCfg.nodePointer[0].priority      = DRVCAN_RX_PRIORITY;
    canCfg.nodePointer[0].typeOfService = IfxSrc_Tos_cpu0;
    IfxMultican_Can_initModule(&s_can, &canCfg);

    /* ── Node 0 (작동하는 예제와 동일) ── */
    IfxMultican_Can_NodeConfig nodeCfg;
    IfxMultican_Can_Node_initConfig(&nodeCfg, &s_can);
    nodeCfg.nodeId    = IfxMultican_NodeId_0;
    nodeCfg.baudrate  = CAN_BAUDRATE;
    nodeCfg.rxPin     = &IfxMultican_RXD0B_P20_7_IN;
    nodeCfg.rxPinMode = IfxPort_InputMode_pullUp;
    nodeCfg.txPin     = &IfxMultican_TXD0_P20_8_OUT;
    nodeCfg.txPinMode = IfxPort_OutputMode_pushPull;
    IfxMultican_Can_Node_init(&s_node, &nodeCfg);

    /* ── MO0: TX (작동하는 예제와 동일) ── */
    {
        IfxMultican_Can_MsgObjConfig txCfg;
        IfxMultican_Can_MsgObj_initConfig(&txCfg, &s_node);
        txCfg.msgObjId           = 0u;
        txCfg.messageId          = CAN_MSG_ID;
        txCfg.frame              = IfxMultican_Frame_transmit;
        txCfg.control.messageLen = IfxMultican_DataLengthCode_8;
        IfxMultican_Can_MsgObj_init(&s_txMsgObj, &txCfg);
    }

    /* ── MO1~6: RX (작동하는 RX 예제 패턴) ── */
    for (i = 0u; i < RX_MO_COUNT; i++)
    {
        IfxMultican_Can_MsgObjConfig rxCfg;
        IfxMultican_Can_MsgObj_initConfig(&rxCfg, &s_node);
        rxCfg.msgObjId            = (uint16)(i + 1u);
        rxCfg.messageId           = s_rxIds[i];
        rxCfg.acceptanceMask      = 0x7FFu;
        rxCfg.frame               = IfxMultican_Frame_receive;
        rxCfg.control.messageLen  = IfxMultican_DataLengthCode_8;
        rxCfg.rxInterrupt.enabled = TRUE;
        rxCfg.rxInterrupt.srcId   = IfxMultican_SrcId_0;
        IfxMultican_Can_MsgObj_init(&s_rxMo[i], &rxCfg);
    }
}

void DrvCan_SendMsg(uint32 id, uint32 dataLow, uint32 dataHigh)
{
    IfxMultican_Message txMsg;
    uint32 retry = 0u;
    IfxMultican_Message_init(&txMsg, id, dataLow, dataHigh,
                             IfxMultican_DataLengthCode_8);
    while ((IfxMultican_Can_MsgObj_sendMessage(&s_txMsgObj, &txMsg)
            == IfxMultican_Status_notSentBusy) && (++retry < 10000u)) {}
}

boolean DrvCan_Receive(CanMsg_t *msg)
{
    uint8 k;
    if (s_rxHead == s_rxTail)
        return FALSE;

    msg->id  = s_rxQueue[s_rxTail].id;
    msg->dlc = s_rxQueue[s_rxTail].dlc;
    for (k = 0u; k < 8u; k++)
        msg->data[k] = s_rxQueue[s_rxTail].data[k];
    s_rxTail = (s_rxTail + 1u) % RX_QUEUE_SIZE;
    return TRUE;
}

/**********************************************************************************************************************
 * \file AppSensorCAN.h
 * \brief Sensor ECU CAN 송신 인터페이스
 *
 * 송신: DRIVE_CMD (0x100), SENSOR_DATA (0x200), MODE_CMD (0x300), EMERGENCY (0x400)
 * 수신: DRIVE_STATUS (0x101)
 *********************************************************************************************************************/
#ifndef APPSENSORCAN_H
#define APPSENSORCAN_H

#include "Ifx_Types.h"

void AppSensorCAN_Init(void);
void AppSensorCAN_Update(void);         /* AppTask_10ms() — DRIVE_CMD 송신 */
void AppSensorCAN_Send100ms(void);      /* AppTask_100ms() — SENSOR_DATA 송신 */
void AppSensorCAN_SendMode(uint8 mode); /* 모드 변경 시 이벤트 송신 */
void AppSensorCAN_SendEmergency(uint8 reason); /* 비상 정지 */

#endif /* APPSENSORCAN_H */

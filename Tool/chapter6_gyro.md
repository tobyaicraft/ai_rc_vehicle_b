# Chapter 6. 자이로 센서 — RC카의 자세를 알다

---

## 6.1 IMU란? — RC카에 필요한 세 가지 감각

지난 챕터에서 RC카는 외부 장애물을 인식하는 눈을 가졌습니다.  
이번 챕터에서는 **자기 자신의 자세를 인식하는 능력**을 추가합니다.

사람은 눈을 감고도 몸이 기울었는지, 어느 방향을 보는지 압니다.  
귓속의 전정기관이 그 역할을 합니다.  
임베디드 시스템에서 같은 역할을 하는 부품이 **IMU(Inertial Measurement Unit)** 입니다.

IMU는 보통 세 종류의 센서가 한 칩에 들어 있습니다.

| 센서 | 측정 대상 | 단위 | RC카에서의 용도 |
|------|-----------|------|----------------|
| 가속도계 (Accelerometer) | 선형 가속도 X/Y/Z | g | 기울기(Roll/Pitch), 충돌 감지 |
| 자이로 (Gyroscope) | 각속도 X/Y/Z | °/s | 회전 속도 → Yaw 각도 적분 |
| 지자기 (Magnetometer) | 자기장 X/Y/Z | μT | 절대 방위각 (이번 프로젝트에서는 미사용) |

세 센서가 모두 있으면 9축 IMU, 가속도+자이로만 있으면 6축 IMU라고 부릅니다.  
우리 RC카에서 쓰는 **MPU9250**은 9축이지만, 모터 노이즈가 지자기 센서에 큰 영향을 주기 때문에 **가속도계 + 자이로만 사용**합니다.

**RC카에서 세 축이 하는 일은 이렇습니다.**

| 축 이름 | 의미 | RC카에서 |
|---------|------|----------|
| Roll | X축 기준 옆으로 기울어짐 | 좌/우로 쏠리는 정도 |
| Pitch | Y축 기준 앞뒤로 기울어짐 | 오르막/내리막 |
| **Yaw** | **Z축 기준 수평 회전** | **현재 방향 — 가장 중요** |

자율주행에서 핵심은 **Yaw**입니다.  
"지금 차가 어느 방향을 보고 있는가"를 알아야 90도, 45도, 30도 정확히 회전할 수 있습니다.

---

## 6.2 MPU9250 연결 구조 — SPI 통신

### 왜 SPI인가?

MPU9250은 SPI와 I²C 둘 다 지원합니다.  
이 프로젝트에서 **SPI(QSPI3)** 를 선택한 이유는 두 가지입니다.

- **속도**: 100Hz 제어 루프(10ms 주기)에서 14바이트(가속도+온도+자이로)를 안정적으로 읽을 수 있어야 합니다.
- **노이즈 내성**: I²C는 오픈 드레인 방식이라 장거리에 취약합니다. SPI는 토템폴 출력으로 더 강건합니다.

### 핀 연결표

MPU9250의 핀 이름이 I²C와 겹쳐서 헷갈리기 쉽습니다.  
SPI 모드에서의 실제 역할을 아래 표로 정리합니다.

| MPU9250 핀 | TC237 핀 | SPI 역할 | 주의사항 |
|-----------|----------|----------|----------|
| VCC | +3.3V | 전원 | **5V 절대 금지** |
| GND | GND | 공통 그라운드 | |
| SCL | P15.3 (SCK) | SPI 클럭 | I²C 이름과 같지만 SPI 클럭 |
| SDA | P15.5 (MOSI) | MCU → IMU | I²C 이름과 같지만 MOSI |
| AD0 | P15.4 (MISO) | IMU → MCU | |
| NCS | P15.2 (GPIO) | Chip Select | Active Low |
| INT | P15.6 (입력) | 데이터 준비 알림 | 현재 미사용 — 폴링 방식 |

### SPI 설정 파라미터

```
클럭 속도  : 1 MHz (read/write 통일)
SPI 모드   : Mode 3 (CPOL=1, CPHA=1)
             → 클럭 idle = HIGH
             → 데이터 샘플링 = 클럭 하강 엣지
데이터 비트: 8bit, MSB First
CS 동작    : NCS Active Low (통신 시작 직전 LOW, 완료 후 HIGH)
```

---

## 6.3 레지스터 읽기/쓰기와 센서 초기화

### SPI 읽기/쓰기 프로토콜

MPU9250과의 모든 통신은 **레지스터 주소 + 데이터** 형식입니다.  
MSB 1비트로 읽기/쓰기를 구분합니다.

```
[쓰기]
  CS=LOW
  → 0_RegAddr (MSB=0 → 쓰기)
  → Data 1바이트
  CS=HIGH

[읽기]
  CS=LOW
  → 1_RegAddr (MSB=1 → 읽기)
  → 더미 0xFF 송신 → 이 클럭 동안 데이터 수신
  CS=HIGH

[연속 읽기 (Multi-byte)]
  CS=LOW
  → 1_시작주소
  → 더미 N바이트 → 데이터 N바이트 수신
  CS=HIGH
  (가속도 6B + 온도 2B + 자이로 6B = 14바이트를 한 번에 읽을 때 사용)
```

### 주요 레지스터

| 주소 | 레지스터 | 설명 |
|------|----------|------|
| 0x6B | PWR_MGMT_1 | 0x00 = 슬립 해제 |
| 0x1A | CONFIG | DLPF (디지털 저역필터) |
| 0x1B | GYRO_CONFIG | ±500 °/s → 0x08 |
| 0x1C | ACCEL_CONFIG | ±2g → 0x00 |
| 0x3B | ACCEL_XOUT_H | 가속도 X 상위 (16bit 시작) |
| 0x43 | GYRO_XOUT_H | 자이로 X 상위 (16bit 시작) |
| 0x75 | WHO_AM_I | 읽으면 0x71 반환 — 연결 확인용 |

### 초기화 순서

`Cpu0_Main.c`에서 초기화 순서가 중요합니다.  
MPU9250은 SPI ISR(인터럽트)이 활성화된 이후에만 초기화할 수 있습니다.

```c
// Cpu0_Main.c
DrvSpi_Init();             // QSPI3 초기화
IfxCpu_enableInterrupts(); // 글로벌 인터럽트 Enable (SPI ISR 필요)
DrvMpu9250_Init();         // MPU9250 초기화 — 반드시 인터럽트 활성화 후
DrvFlash_LoadCalibration(); // 모터 캘리브레이션 Flash → RAM 복원
```

인터럽트 활성화 전에 `DrvMpu9250_Init()`을 호출하면 SPI 전송이 완료되지 않아 초기화가 실패합니다.

---

## 6.4 자세 추정 — 캘리브레이션과 Complementary Filter

### Raw 값 → 물리량 환산

MPU9250은 16비트 부호 있는 정수(±32768)를 출력합니다.  
설정한 풀스케일에 따라 감도가 달라집니다.

```
자이로 ±500°/s 설정 (GYRO_CONFIG = 0x08):
  감도 = 65.5 LSB/(°/s)
  각속도(°/s) = Raw / 65.5

가속도 ±2g 설정 (ACCEL_CONFIG = 0x00):
  감도 = 16384 LSB/g
  가속도(g) = Raw / 16384
```

`DrvMpu9250.c`의 상수 정의:

```c
#define ACCEL_SENSITIVITY   16384.0f   /* ±2g */
#define GYRO_SENSITIVITY      65.5f   /* ±500°/s */
```

### 부팅 시 바이어스 캘리브레이션 (100 샘플, 1초)

자이로는 RC카가 정지해 있어도 "+0.3°/s 회전 중"이라고 보고할 수 있습니다.  
이 오차(바이어스)가 적분되면 1분에 18도가 쌓입니다.

그래서 `DrvMpu9250.c`는 **부팅 직후 1초 동안 정지 상태의 평균값을 바이어스로 저장**합니다.

```c
// DrvMpu9250.c — updateAttitude() 내부

static float32 s_gyroOffsetYaw  = 0.0f;  // Yaw 자이로 바이어스
static boolean s_calibrated     = FALSE;
static uint16  s_calibCount     = 0u;

if (!s_calibrated) {
    // 100 샘플 수집 (10ms × 100 = 1초)
    s_gyroOffsetRoll  += rollRate;
    s_gyroOffsetPitch += pitchRate;
    s_gyroOffsetYaw   += yawRate;
    s_calibCount++;

    if (s_calibCount >= 100u) {
        s_gyroOffsetRoll  /= 100.0f;
        s_gyroOffsetPitch /= 100.0f;
        s_gyroOffsetYaw   /= 100.0f;  // 평균 = 바이어스
        s_calibrated = TRUE;
        s_roll = 0.0f; s_pitch = 0.0f; s_yaw = 0.0f;
    }
    return;  // 캘리브레이션 완료 전에는 자세 계산 안 함
}

// 이후 측정값에서 바이어스 제거
yawRate -= s_gyroOffsetYaw;
```

**중요**: 부팅 후 1초간 RC카를 움직이지 않아야 합니다.  
이 1초 동안 LED가 빠르게 점멸하면 캘리브레이션 중임을 나타냅니다.

### Roll/Pitch — Complementary Filter

Roll과 Pitch는 자이로 적분값과 가속도계 값을 **상보 필터(Complementary Filter)** 로 융합합니다.

```c
#define FILTER_ALPHA  0.96f   // 자이로 신뢰도 96%
#define DT            0.01f   // 10ms 주기

// 가속도계 기반 각도 (오프셋 보정)
float32 rollAcc  = atan2f(-ax, az) * RAD_TO_DEG - s_rollOffset;
float32 pitchAcc = atan2f(ay, sqrtf(ax*ax + az*az)) * RAD_TO_DEG - s_pitchOffset;

// Complementary Filter: α × 자이로 + (1-α) × 가속도
s_roll  = FILTER_ALPHA * (s_roll  + rollRate  * DT) + (1.0f - FILTER_ALPHA) * rollAcc;
s_pitch = FILTER_ALPHA * (s_pitch + pitchRate * DT) + (1.0f - FILTER_ALPHA) * pitchAcc;
```

자이로는 빠른 변화를 잘 잡고, 가속도계는 장기 드리프트를 억제합니다.  
α=0.96이면 자이로 96% + 가속도계 4%로 융합합니다.

### Yaw — 순수 자이로 적분 + 데드존

Yaw는 가속도계로 보정할 수 없습니다(중력은 Z축이라 수평 회전 정보가 없음).  
대신 **바이어스 제거 + 데드존**으로 드리프트를 최소화합니다.

```c
#define YAW_DEADZONE  1.5f   // ±1.5°/s 이하는 노이즈로 간주 → 0으로 처리

// 바이어스 제거 후
yawRate -= s_gyroOffsetYaw;

// 데드존: 미세한 노이즈는 적분 안 함
if (yawRate > YAW_DEADZONE || yawRate < -YAW_DEADZONE) {
    s_yaw += yawRate * DT;  // Yaw 적분
}
```

### UART 출력 형식

`DrvMpu9250_SendUart()`는 100ms마다 자세 데이터를 전송합니다.

```
R:+001.2,P:-000.5,Y:+089.7
```

PC의 `panel.py`가 이 데이터를 수신해서 대시보드에 시각화합니다.

---

## 6.5 각도 기반 회전 제어 — 90도 정확히 돌기

### 시스템 구조 한눈에 보기

```
[panel.py] → BLE/UART → [AppProtocol.c] → g_vehicleCmd/g_vehicleSpeed
                                                     ↓
                                           [AppVehicle_Update()]
                                                     ↓
                                         Yaw 상태 머신 (AppVehicle.c)
                                                     ↓
                                           [DrvMpu9250_GetYaw()]
                                           [DrvMotor_SetDuty()]
```

### VehicleCommand — 회전 명령 목록

```c
// AppVehicle.h
typedef enum {
    VEHICLE_STOP       = 0,
    VEHICLE_FORWARD    = 1,
    VEHICLE_REVERSE    = 2,
    VEHICLE_SPIN_LEFT  = 3,
    VEHICLE_SPIN_RIGHT = 4,
    VEHICLE_TURN90_L   = 5,   // 90도 좌회전 (Yaw 기반)
    VEHICLE_TURN90_R   = 6,   // 90도 우회전 (Yaw 기반)
    VEHICLE_YAW_ZERO   = 7    // 현재 Yaw를 0으로 복귀
} VehicleCommand;
```

### 프로토콜 패킷 — BLE에서 명령 보내기

```
패킷 구조: AA [LEN] [CMD] [PAYLOAD...] [CHK] 55

90도 우회전 명령:
  AA 03 01 06 [speed] [CHK] 55
  CMD=0x01(MOVE), DIR=0x06(TURN90_R), SPEED=0~100

90도 좌회전 명령:
  AA 03 01 05 [speed] [CHK] 55
  CMD=0x01(MOVE), DIR=0x05(TURN90_L), SPEED=0~100

Yaw 0도 복귀 명령:
  AA 03 01 07 [speed] [CHK] 55
  CMD=0x01(MOVE), DIR=0x07(YAW_ZERO), SPEED=0~100
```

### 90도 회전 상태 머신 (AppVehicle.c)

회전 명령이 들어오면 `AppVehicle_Update()`가 10ms마다 Yaw를 체크하며 회전을 제어합니다.

```c
// AppVehicle.c — 설정 상수
#define TURN90_TARGET    90.0f   // 목표 각도
#define TURN90_MARGIN     3.0f   // 도달 판정 여유 (±3°)
#define TURN90_TIMEOUT  300u     // 타임아웃 (300 × 10ms = 3초)
```

**핵심 함수 — yawDelta(): ±180° 정규화**

Yaw가 179°에서 회전해 -179°가 되는 경우처럼 경계를 넘을 때 각도 차이를 올바르게 계산합니다.

```c
static float32 yawDelta(float32 current, float32 start)
{
    float32 d = current - start;
    if (d >  180.0f) d -= 360.0f;
    if (d < -180.0f) d += 360.0f;
    return d;
}
```

**회전 시작 트리거**

```c
if (g_vehicleCmd == VEHICLE_TURN90_R || g_vehicleCmd == VEHICLE_TURN90_L) {
    s_turn90Active   = TRUE;
    s_turn90Dir      = (g_vehicleCmd == VEHICLE_TURN90_R) ? 1 : -1;
    s_turn90StartYaw = DrvMpu9250_GetYaw();  // 시작 Yaw 기록
    s_turn90Counter  = 0u;
    return;
}
```

**회전 중 루프 (10ms마다 실행)**

```c
if (s_turn90Active) {
    float32 delta    = yawDelta(DrvMpu9250_GetYaw(), s_turn90StartYaw);
    float32 absDelta = (delta < 0.0f) ? -delta : delta;
    s_turn90Counter++;

    // 목표 도달(±3°) 또는 타임아웃(3초) → 정지
    if ((absDelta >= (TURN90_TARGET - TURN90_MARGIN)) ||
        (s_turn90Counter >= TURN90_TIMEOUT)) {
        s_turn90Active = FALSE;
        g_vehicleCmd   = VEHICLE_STOP;
        DrvMotor_Coast(MOTOR_FL); DrvMotor_Coast(MOTOR_FR);
        DrvMotor_Coast(MOTOR_RL); DrvMotor_Coast(MOTOR_RR);
        return;
    }

    // 회전 계속
    if (s_turn90Dir > 0) {  // 우회전: 왼쪽 전진 / 오른쪽 후진
        DrvMotor_SetDuty(MOTOR_FL,  turnFL);
        DrvMotor_SetDuty(MOTOR_FR, -turnFR);
        DrvMotor_SetDuty(MOTOR_RL,  turnRL);
        DrvMotor_SetDuty(MOTOR_RR, -turnRR);
    } else {                // 좌회전: 왼쪽 후진 / 오른쪽 전진
        DrvMotor_SetDuty(MOTOR_FL, -turnFL);
        DrvMotor_SetDuty(MOTOR_FR,  turnFR);
        DrvMotor_SetDuty(MOTOR_RL, -turnRL);
        DrvMotor_SetDuty(MOTOR_RR,  turnRR);
    }
    return;
}
```

### 모터 Speed 계산 — 배터리 보상

배터리 전압이 내려가면 같은 Duty에서 모터 출력이 줄어듭니다.  
`AppVehicle.c`는 배터리 전압을 측정해서 Duty를 자동으로 보상합니다.

```c
static sint16 getBatCompensation(void)
{
    uint16 batMv = DrvAdc_GetBatteryMv();
    if ((batMv == 0u) || (batMv >= BAT_VREF_MV)) return 0;
    if (batMv <= BAT_VMIN_MV)                    return BAT_COMP_MAX;
    return (sint16)(((uint32)(BAT_VREF_MV - batMv) * BAT_COMP_MAX)
                    / (BAT_VREF_MV - BAT_VMIN_MV));
}

// 실제 모터 Duty = (캘리브레이션 Duty + 배터리 보상) × 속도%
sint16 comp = getBatCompensation();
sint16 spdFL = (sint16)(((float32)g_calDutyFL + comp) * g_vehicleSpeed / 100.0f);
```

### 회전 팩터 — 전/후륜 독립 조정

4륜 RC카는 좌우 회전 시 전륜과 후륜의 회전 반경이 달라서 한쪽을 더 빠르게 돌려야 합니다.  
`g_calTurnFront`, `g_calTurnRear`로 전/후륜 회전 강도를 독립적으로 캘리브레이션합니다.

```c
sint16 turnFL = (sint16)(((float32)g_calDutyFL + comp)
                         * g_calTurnFront / 100.0f * g_vehicleSpeed / 100.0f);
sint16 turnRL = (sint16)(((float32)g_calDutyRL + comp)
                         * g_calTurnRear  / 100.0f * g_vehicleSpeed / 100.0f);
```

---

## 6.6 45도, 30도 — 임의 각도로 확장하기

현재 코드는 90도 회전만 정의되어 있습니다.  
하지만 상태 머신의 목표값(`TURN90_TARGET`)만 바꾸면 어떤 각도든 동일한 구조로 동작합니다.

### 임의 각도 회전 확장 방법

**1단계 — VehicleCommand에 새 명령 추가**

```c
// AppVehicle.h 확장
typedef enum {
    VEHICLE_STOP       = 0,
    VEHICLE_FORWARD    = 1,
    VEHICLE_REVERSE    = 2,
    VEHICLE_SPIN_LEFT  = 3,
    VEHICLE_SPIN_RIGHT = 4,
    VEHICLE_TURN90_L   = 5,
    VEHICLE_TURN90_R   = 6,
    VEHICLE_YAW_ZERO   = 7,
    VEHICLE_TURN_L     = 8,   // 임의 각도 좌회전
    VEHICLE_TURN_R     = 9    // 임의 각도 우회전
} VehicleCommand;

extern volatile float32 g_turnTargetAngle;  // 목표 각도 전달 변수
```

**2단계 — 프로토콜 패킷 정의**

```
임의 각도 우회전 (예: 45도):
  AA 04 01 09 [angle_int] [speed] [CHK] 55
  CMD=0x01(MOVE), DIR=0x09(TURN_R), ANGLE=45, SPEED=50
```

**3단계 — AppVehicle.c 상태 머신 일반화**

```c
#define TURN_MARGIN    3.0f
#define TURN_TIMEOUT  300u

// 트리거
if (g_vehicleCmd == VEHICLE_TURN_R || g_vehicleCmd == VEHICLE_TURN_L) {
    s_turn90Active   = TRUE;
    s_turn90Dir      = (g_vehicleCmd == VEHICLE_TURN_R) ? 1 : -1;
    s_turn90StartYaw = DrvMpu9250_GetYaw();
    s_turnTarget     = g_turnTargetAngle;  // 45.0f, 30.0f, 90.0f 등
    s_turn90Counter  = 0u;
    return;
}

// 루프 내 도달 판정
if (absDelta >= (s_turnTarget - TURN_MARGIN)) { ... }
```

**AI 프롬프트 예시:**

```
AppVehicle.c의 90도 회전 상태 머신을 임의 각도로 일반화해줘.

현재 구조:
- TURN90_TARGET = 90.0f (고정 상수)
- VEHICLE_TURN90_L/R 두 개의 명령

요청 사항:
- g_turnTargetAngle 변수로 목표 각도를 런타임에 전달
- VEHICLE_TURN_L/R 명령으로 통합
- 45도, 30도, 90도 모두 동일한 코드로 처리
- 프로토콜 패킷에서 angle 1바이트(1~180)를 추가로 받도록 AppProtocol.c도 수정
```

---

## 6.7 TEST 모드 — 외란이 들어와도 자리를 지키다

### TEST 모드란?

`VEHICLE_MODE_TEST`는 RC카가 **직진하면서 Yaw가 벗어나면 자동으로 방향을 보정**하는 모드입니다.

사람이 RC카를 살짝 밀거나 바닥이 미끄러워도 원래 방향을 유지합니다.  
자율주행의 가장 기초적인 형태 — **경로 유지(heading hold)** 를 구현합니다.

### 동작 원리

```
AppTask_10ms() 호출 (10ms마다)
        ↓
g_vehicleMode == VEHICLE_MODE_TEST ?
        ↓ YES
현재 Yaw 읽기
        ↓
|Yaw| > 15° ?
  ├─ YES → VEHICLE_YAW_ZERO 명령 (방향 보정)
  └─ NO  → VEHICLE_FORWARD 명령 (직진 유지)
```

### 코드 — AppTask.c

```c
// AppTask.c
#define TEST_YAW_TRIGGER   15.0f   // Yaw 보정 트리거 임계값 (°)

void AppTask_10ms(void)
{
    if (g_vehicleMode == VEHICLE_MODE_TEST) {
        if (!AppVehicle_IsTurning()) {          // 회전 완료 후에만 판단
            float32 yaw    = DrvMpu9250_GetYaw();
            float32 absYaw = (yaw < 0.0f) ? -yaw : yaw;

            if (absYaw > TEST_YAW_TRIGGER)
                g_vehicleCmd = VEHICLE_YAW_ZERO;   // 자동 방향 보정
            else
                g_vehicleCmd = VEHICLE_FORWARD;    // 직진 유지
        }
    }
    else if (g_vehicleMode == VEHICLE_MODE_MANUAL ||
             g_vehicleMode == VEHICLE_MODE_CALIB) {
        // MOVE 타임아웃: 200ms 동안 명령 없으면 자동 정지
        if ((g_1ms_counter - g_lastMoveTime) > MOVE_TIMEOUT_MS)
            g_vehicleCmd = VEHICLE_STOP;
    }

    AppVehicle_Update();
    DrvMpu9250_ReadSensors();   // IMU 100Hz 폴링
}
```

### YAW_ZERO 상태 머신 — AppVehicle.c

Yaw 0도 복귀 명령(`VEHICLE_YAW_ZERO`)을 받으면 현재 Yaw 부호에 따라 반대 방향으로 회전합니다.

```c
// AppVehicle.c 설정 상수
#define YAW_ZERO_MARGIN    5.0f   // 0도 도달 판정 여유 (±5°)
#define YAW_ZERO_TIMEOUT  500u    // 타임아웃 (500 × 10ms = 5초)

// 트리거: 방향 결정
if (g_vehicleCmd == VEHICLE_YAW_ZERO) {
    float32 curYaw = DrvMpu9250_GetYaw();
    float32 absYaw = (curYaw < 0.0f) ? -curYaw : curYaw;

    if (absYaw <= YAW_ZERO_MARGIN) {   // 이미 ±5° 이내 → 보정 불필요
        g_vehicleCmd = VEHICLE_STOP;
        return;
    }

    s_yawZeroActive = TRUE;
    s_yawZeroDir    = (curYaw > 0.0f) ? 1 : -1;  // Yaw > 0이면 우회전으로 돌아옴
    s_yawZeroCounter = 0u;
    return;
}

// 루프: 0도 복귀
if (s_yawZeroActive) {
    float32 absYaw = fabsf(DrvMpu9250_GetYaw());
    s_yawZeroCounter++;

    if ((absYaw <= YAW_ZERO_MARGIN) || (s_yawZeroCounter >= YAW_ZERO_TIMEOUT)) {
        s_yawZeroActive = FALSE;
        g_vehicleCmd    = VEHICLE_STOP;
        DrvMotor_Coast(MOTOR_FL); DrvMotor_Coast(MOTOR_FR);
        DrvMotor_Coast(MOTOR_RL); DrvMotor_Coast(MOTOR_RR);
        return;
    }
    // 이후 회전 모터 구동 ...
}
```

### TEST 모드 사용 방법

```
1. panel.py에서 MODE 버튼 → TEST 선택
   패킷: AA 02 02 03 [CHK] 55

2. MOVE 버튼 → FORWARD + 속도 설정
   패킷: AA 03 01 01 50 [CHK] 55  (speed=50%)

3. RC카가 직진하며 Yaw를 자동 모니터링
   → Yaw > ±15° 벗어나면 자동으로 0도 복귀 후 직진 재개
```

**주의**: TEST 모드에서는 MOVE 패킷의 방향(DIR) 필드가 무시됩니다.  
방향 제어는 태스크가 담당하고, MOVE 패킷에서는 속도(SPEED)만 반영합니다.

---

## 6.8 시스템 전체 흐름 정리

### 태스크 주기와 역할

| 주기 | 태스크 | IMU 관련 작업 |
|------|--------|--------------|
| **1ms** | Task_1ms | UART 수신 → 패킷 파서 → g_vehicleCmd 갱신 |
| **10ms** | Task_10ms | DrvMpu9250_ReadSensors() → Yaw 갱신 → AppVehicle_Update() |
| **100ms** | Task_100ms | DrvMpu9250_SendUart() → "R:xx,P:xx,Y:xx" 전송 |

### 부팅 시퀀스 — IMU 관점

```
전원 ON
  ↓
DrvSpi_Init()          QSPI3 설정 (Mode3, 1MHz)
  ↓
IfxCpu_enableInterrupts()
  ↓
DrvMpu9250_Init()      WHO_AM_I 확인 → 슬립 해제 → 레지스터 설정
  ↓
[1초 대기 — 캘리브레이션]
  → 100 샘플 수집
  → Gyro 바이어스 계산 (s_gyroOffsetYaw 등)
  → s_calibrated = TRUE
  → Yaw = 0 초기화
  ↓
정상 동작 시작
  → 10ms마다 Yaw 적분
  → 100ms마다 UART 출력
```

### 각도 제어 정확도 — 드리프트 한계와 보정

| 조건 | 기대 정확도 |
|------|------------|
| 짧은 회전 (< 3초) | ±3° 이내 (TURN90_MARGIN) |
| 캘리브레이션 후 정지 상태 | 드리프트 < 0.1°/s |
| TEST 모드 직진 | Yaw ±15° 이내 자동 유지 |
| 장시간 누적 (> 30초) | 드리프트 누적 가능 — 재캘리브레이션 필요 |

자이로만으로 Yaw를 적분하는 구조는 **단기 회전에서는 충분히 정확**합니다.  
장시간 자율주행에서는 지자기 센서나 엔코더를 추가해 드리프트를 보정하는 것이 다음 단계입니다.

---

## 💡 핵심 정리

- **MPU9250 = 9축 IMU** — 이 프로젝트에서는 가속도(±2g) + 자이로(±500°/s)만 사용
- **SPI(QSPI3) Mode3, 1MHz** — 인터럽트 활성화 이후에 초기화해야 함
- **부팅 1초 캘리브레이션** — 100 샘플로 자이로 바이어스 자동 제거
- **Roll/Pitch = Complementary Filter** (α=0.96): 자이로 96% + 가속도 4%
- **Yaw = 순수 자이로 적분** + 데드존(±1.5°/s) — 바이어스 제거가 핵심
- **90도 회전 상태 머신**: 시작 Yaw 기록 → yawDelta() 계산 → ±3° 내 도달 시 Coast 정지
- **임의 각도(45°, 30°)**: 목표값만 바꾸면 동일한 상태 머신으로 동작
- **TEST 모드**: Yaw > ±15° 이탈 시 YAW_ZERO 자동 명령 → 외란 보정 후 직진 복귀
- **배터리 보상**: 전압 저하 시 Duty 자동 증가 → 일정한 회전 특성 유지

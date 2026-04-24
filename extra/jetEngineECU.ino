/*
버전: 1.1.0404.1
최종 수정: 2024-04-04 17:35
*/

#include <string.h>
#include <ESP32_Servo.h>
// #include <Adafruit_BMP085.h>
#include <max6675.h>
#include "BluetoothSerial.h"

BluetoothSerial BtSerial;

long btTime = 0;
long btDelay = 500;

unsigned long lastflash;
int RPM;

void ICACHE_RAM_ATTR counter() {
  RPM++;
}

/* 이그니터 */
#define IGNITER_VOLTAGE_PIN 33  // 이그니터 전압 설정 핀
// #define IGNITER_TRIGGER_PIN 17 // 이그니터 출력 설정 핀
#define IGNITER_TRIGGER_PIN 2  // 이그니터 출력 설정 핀

double igniterVoltage;

/* 솔레노이드 밸브1 */
#define VALVE1_VOLTAGE_PIN 26  // 솔레노이드 밸브 전압 설정 핀
// #define VALVE1_TRIGGER_PIN 2  // 솔레노이드 밸브 출력 설정 핀
double valve1Voltage;

/* 솔레노이드 밸브2 */
#define VALVE2_VOLTAGE_PIN 27  // 솔레노이드 밸브 전압 설정 핀
#define VALVE2_TRIGGER_PIN 15  // 솔레노이드 밸브 출력 설정 핀
double valve2Voltage;

/* 연료 펌프 */
#define PUMP_VOLTAGE_PIN 25  // 연료 펌프 전압 설정 핀
#define PUMP_TRIGGER_PIN 4   // 연료 펌프 출력 설정 핀
#define PUMP_PWM_PIN 12      // 연료 펌프 PWM 출력 핀
#define PUMP_PULSE_PIN 13    // 연료 펌프 펄스 입력 핀
double pumpVoltage;
int pumpSpeed;

/* 스타터 모터 */
Servo STARTER_MOTOR;
#define STARTER_MOTOR_PIN 23      // BLDC모터 핀
#define STARTER_MOTOR_RPM_PIN 14  // RPM 센서핀
int motorSpeed;

int RPM_Value = 0;

/* RC 수신기 */
#define IBUS_BUFFSIZE 32
#define IBUS_MAXCHANNELS 6
static uint8_t ibusIndex = 0;
static uint8_t ibus[IBUS_BUFFSIZE] = { 0 };
static uint16_t rcValue[IBUS_MAXCHANNELS];
static boolean rxFrameDone;

int CH1_WIDTH;
int CH2_WIDTH;
int CH3_WIDTH;
int CH4_WIDTH;

/* 전압 센서 */
double R1 = 30000.0;
double R2 = 7500.0;
double referenceVoltage = 3;  // ESP32의 실측정 전압 (사용 전 동기화 할 것)
double adcResolution = 4096.0;

/* 안전 모드 */
boolean isSafeLocked = true;
boolean prevSafeState = true;

/* BMP180 기압 센서 */
// Adafruit_BMP085 bmp;

// int BMP_Temperature = 0;
// int BMP_Pressure = 0;
// double BMP_Altitude = 0;
// boolean isInitBMP = false;

/* MAX6675 센서 */
#define THERMO_CLK_PIN 18
#define THERMO_CS_PIN 5
#define THERMO_DO_PIN 19
MAX6675 thermocouple(THERMO_CLK_PIN, THERMO_CS_PIN, THERMO_DO_PIN);
double MAX_Temperature = 0;
boolean isInitMAX = false;

/* 설정 */
boolean isShowRC = false;
boolean isShowBMP = false;
boolean isShowTemp = false;
boolean isShowVoltage = false;
boolean isShowRPM = false;
boolean isShowThrotle = false;

boolean isRunIgniter = false;
boolean isRunValve1 = false;
boolean isRunValve2 = false;
boolean isRunPump = false;
boolean isRunStartMotor = false;

boolean isStartUp = false;
boolean isRetry = false;
boolean isRun = false;
boolean isIdle = false;
boolean isAfterShutdown = false;
boolean isError = false;

boolean updateRPM = false;
boolean updateTargetRPM = false;

boolean updatePhase = false;
boolean Phase1 = false;
boolean Phase2 = false;
boolean Phase3 = false;

int repeatCount = 0;        // 현재 반복 횟수 (건들지 말 것)
int motorSpeedPercent = 7;  // 0 ~ 100까지의 값 (건들지 말 것)
int pumpSpeedPercent = 35;  // 0 ~ 100까지의 값

boolean isCH3S1 = false;
boolean isCH3S2 = false;
boolean isCH3S3 = false;

/*-----------------------------------------------------------------------------*/

int Phase0_Starter_Motor_Rpm = 1500;  // 전원 인가 후 목표 RPM
int Phase3_Starter_Motor_Rpm = 8000;  // 페이즈 3 진입 RPM

int Startup_Engine_Rpm = 9000;  // 엔진 시동 RPM (스타터 모터 동작 중지 시점)
int Idle_Engine_Rpm = 25000;    // 엔진 아이들 RPM (RC or App 스로틀 조작 시점)
int Max_Engine_Rpm = 63000;     // 엔진 최대 RPM (IDLE상태에서 해당 값에 도달 시, 연료 펌프 값을 기본으로 조정)

int Phase3_Temperature = 45;    // 페이즈 3 진입 온도
int StartUp_Temperature = 90;   // 점화기 동작 중지 온도
int Maximum_Temperature = 850;  // 엔진 최대 온도 (동작 중지)

int Phase0_Time = 0;      // 페이즈 0단계 시간 (ms 단위) (이그니터 동작)
int Phase1_Time = 1000;   // 페이즈 1단계시간(ms 단위)(s,motor 이후 연료분사까지 시간)
int Phase2_Time = 15000;  // 페이즈 2단계 시간 (분사 후 온도 체크 까지)
int Phase3_Time = 15000;  // 페이즈 3단계 시간 (재시작 딜레이)

int setRepeatNumber = 0;  // 재시동 반복 횟수 설정

int Cooling_Temperature = 95;  // 세이프 모드 시, 쿨링 동작 기준 온도
int Cooling_Rpm = 3000;        // 쿨링 모드 타겟 RPM

int pumpDefualtPercent = 27;  // 펌프 초기 값
int pumpStartUpPercent = 25;  // 점화 후 펌프 값
int pumpMaxPercent = 60;      // 펌프 최대 값
int pumpStartUpPercentRaw = 0;

int speedUpdateResolution = 1;  // 모터 업데이트 값 해상도 (0.5초 마다 변하는 값 0.5초마다 증가시키거나 감소함)

int SensingMagnetPerRotate = 1;  // 1회전당 자석 감지 횟수

int IgniterVoltage = 121;  // 이그니터 전압 120~130의 값으로만 조정

int throtleUpdateDelay = 250;  // ms단위 절대 1000을 넘기지 말 것 (성능 영향 심각)

void PHASE0() {
  isRunIgniter = true;  // 점화기 켜짐
}

void PHASE1() {
  isRunStartMotor = true;  // 스타터 모터 켜짐

  controlRPM(Phase0_Starter_Motor_Rpm);
}

void PHASE2() {
  isRunStartMotor = true;  // 스타터 모터 켜짐

  controlRPM(Phase0_Starter_Motor_Rpm);

  isRunValve1 = true;
  isRunValve2 = true;

  if (RPM_Value > 1000) {
    isRunPump = true;
    pumpSpeedPercent = pumpDefualtPercent;  // 초기 펌프 값
  }
}

void PHASE3() {
  if (MAX_Temperature > Phase3_Temperature && RPM_Value > Phase0_Starter_Motor_Rpm) {
    if (RPM_Value < Startup_Engine_Rpm && isRun == false) {
      controlRPM(Phase3_Starter_Motor_Rpm);
    } else if (RPM_Value >= Startup_Engine_Rpm) {
      isRun = true;
      isRunStartMotor = false;
      motorSpeedPercent = 0;
      controlRPM(0);
    }

    if (RPM_Value > Idle_Engine_Rpm) {
      IDLE();
    }

    if (MAX_Temperature > StartUp_Temperature) {
      isRunIgniter = false;
    }
  } else if (MAX_Temperature <= Phase3_Temperature || RPM_Value < Phase0_Starter_Motor_Rpm) {
    if (!isRetry) {
      Serial.println("Start Failed.");

      isRetry = true;

      isRunStartMotor = false;
      motorSpeedPercent = 0;
      isRun = false;
      isIdle = false;
      isRunIgniter = false;
      isRunPump = false;
      pumpSpeedPercent = 0;

      isRunValve1 = false;
      isRunValve2 = false;

      Serial.print(isRunStartMotor);
      Serial.print("/");
      Serial.println(motorSpeedPercent);
    }
  }
}

void IDLE() {
  if (!isIdle) {
    isIdle = true;
    Serial.println("IDLE ON.");
  }

  //Serial.println(pumpSpeed);
}

/*-----------------------------------------------------------------------------*/

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200);
  BtSerial.begin("ESP32_JET_ECU");

  // bmp.begin();

  pinMode(IGNITER_TRIGGER_PIN, OUTPUT);
  // pinMode(VALVE1_TRIGGER_PIN, OUTPUT);
  pinMode(VALVE2_TRIGGER_PIN, OUTPUT);
  pinMode(PUMP_TRIGGER_PIN, OUTPUT);
  pinMode(PUMP_PWM_PIN, OUTPUT);

  pinMode(IGNITER_VOLTAGE_PIN, INPUT);
  // pinMode(VALVE1_VOLTAGE_PIN, INPUT);
  pinMode(VALVE2_VOLTAGE_PIN, INPUT);
  pinMode(PUMP_VOLTAGE_PIN, INPUT);

  attachInterrupt(digitalPinToInterrupt(STARTER_MOTOR_RPM_PIN), counter, FALLING);

  STARTER_MOTOR.attach(STARTER_MOTOR_PIN);
  pinMode(STARTER_MOTOR_RPM_PIN, INPUT);
  STARTER_MOTOR.write(60);
  delay(2000);

  pumpStartUpPercentRaw = map(pumpStartUpPercent, 0, 100, 0, 255);
}

void loop() {
  readSerial();
  sendBtSerial();

  safeLocking();

  // igniterVoltage = readVoltage(IGNITER_VOLTAGE_PIN);
  // valve1Voltage = readVoltage(VALVE1_VOLTAGE_PIN);
  // valve2Voltage = readVoltage(VALVE2_VOLTAGE_PIN);
  // pumpVoltage = readVoltage(PUMP_VOLTAGE_PIN);

  readRC();
  readRPM();
  readBMP();
  readTemp();

  showVoltage();
  showRC();
  showRPM();
  showBMP();
  showTemp();

  runIginter();
  runValve();
  runPump();
  runStartMotor();

  runEngine();

  delay(1);
}

void safeLocking() {
  // if (CH1_WIDTH < 15 && CH2_WIDTH < 15 && CH3_WIDTH < 15 && CH4_WIDTH > 165 && !isSafeLocked) {
  //   isSafeLocked = true;
  //   isAfterShutdown = true;
  //   shutdown();
  // }

  if (CH1_WIDTH > 175 && CH2_WIDTH < 5 && CH3_WIDTH < 5 && CH4_WIDTH < 5 && isSafeLocked) {
    isSafeLocked = false;
    isAfterShutdown = false;
  }

  if (MAX_Temperature > Maximum_Temperature && !isSafeLocked) {
    isSafeLocked = true;
    shutdown();
  }
}

double readVoltage(int adcInputPin) {
  double adcVoltageValue = (analogRead(adcInputPin) * referenceVoltage) / adcResolution;
  double readVoltageValue = adcVoltageValue / (R2 / (R1 + R2));

  if (readVoltageValue > 3.0) {
    return readVoltageValue - 2.0;
  } else {
    return 0;
  }
}

void readSerial() {
  if (Serial.available()) {
    String str = Serial.readString();

    if (str == "rc") {
      isShowRC = !isShowRC;
    } else if (str == "bmp") {
      // isShowBMP = !isShowBMP;
    } else if (str == "temp") {
      isShowTemp = !isShowTemp;
    } else if (str == "igniter") {
      isRunIgniter = !isRunIgniter;
    } else if (str == "valve") {
      isRunValve1 = !isRunValve1;
      isRunValve2 = !isRunValve2;
    } else if (str == "pump") {
      isRunPump = !isRunPump;
    } else if (str == "safe") {
      isSafeLocked = !isSafeLocked;
    } else if (str == "voltage") {
      isShowVoltage = !isShowVoltage;
    } else if (str == "rpm") {
      isShowRPM = !isShowRPM;
    } else if (str == "start") {
      isStartUp = !isStartUp;
    } else if (str == "throtle") {
      isShowThrotle = !isShowThrotle;
    }
  }
}

void sendBtSerial() {
  unsigned long time = millis();
  if (time - btTime >= btDelay) {
    btTime = time;
    BtSerial.print(CH3_WIDTH);
    BtSerial.print("/");
    BtSerial.print(RPM_Value);
    BtSerial.print("/");
    // BtSerial.print(BMP_Altitude);
    // BtSerial.print("/");
    BtSerial.print(MAX_Temperature);
    BtSerial.println("#");
  }
}

void readRC() {
  rxFrameDone = false;

  if (Serial2.available()) {
    uint8_t val = Serial2.read();

    if (ibusIndex == 0 && val != 0x20) {
      ibusIndex = 0;
      return;
    }
    if (ibusIndex == 1 && val != 0x40) {
      ibusIndex = 0;
      return;
    }

    if (ibusIndex == IBUS_BUFFSIZE) {
      ibusIndex = 0;
      int high = 3;
      int low = 2;
      for (int i = 0; i < IBUS_MAXCHANNELS; i++) {
        rcValue[i] = (ibus[high] << 8) + ibus[low];
        high += 2;
        low += 2;
      }
      CH1_WIDTH = map(rcValue[0], 1000, 2000, 0, 180);
      CH2_WIDTH = map(rcValue[1], 1000, 2000, 0, 180);
      CH3_WIDTH = map(rcValue[2], 1000, 2000, 0, 180);
      CH4_WIDTH = map(rcValue[3], 1000, 2000, 0, 180);

      rxFrameDone = true;
      return;
    } else {
      ibus[ibusIndex] = val;
      ibusIndex++;
    }
  }
}

void readRPM() {
  static unsigned long timer;

  if (updateRPM == false) {
    timer = millis();
    updateRPM = true;
  }

  if (updateRPM && ((millis() - timer) >= 1000)) {
    noInterrupts();
    RPM_Value = RPM * 60 / SensingMagnetPerRotate;
    RPM = 0;
    interrupts();
    updateRPM = false;
  }
}

void readBMP() {
  // static unsigned long timer;

  // if (isInitBMP == false)
  // {
  //   timer = millis();
  //   isInitBMP = true;
  // }

  // if (millis() - timer > 250)
  // {
  //   timer = millis();
  //   BMP_Temperature = bmp.readTemperature();
  //   BMP_Pressure = bmp.readSealevelPressure();
  //   BMP_Altitude = bmp.readAltitude(101500);
  //   isInitBMP = false;
  // }
}

void readTemp() {
  static unsigned long timer;

  if (isInitMAX == false) {
    timer = millis();
    isInitMAX = true;
  }

  if (isInitMAX && ((millis() - timer) >= 1000)) {
    MAX_Temperature = thermocouple.readCelsius();
    isInitMAX = false;
  }
}

void showRC() {
  if (isShowRC) {
    // Serial.print(CH1_WIDTH);
    // Serial.print(" ");
    // Serial.print(CH2_WIDTH);
    // Serial.print(" ");
    // Serial.print(CH3_WIDTH);
    // Serial.print(" ");
    // Serial.println(CH4_WIDTH);

    Serial.println(CH3_WIDTH);
  }
}

void showRPM() {
  if (isShowRPM) {
    Serial.print("RPM: ");
    Serial.println(RPM_Value);
  }
}

void showBMP() {
  // if (isShowBMP)
  // {
  //   Serial.print("Pressure: ");
  //   Serial.print(BMP_Pressure);
  //   Serial.print(" | Altitude: ");
  //   Serial.println(BMP_Altitude);
  // }
}

void showTemp() {
  if (isShowTemp) {
    Serial.print("Temperature: ");
    Serial.println(MAX_Temperature);
  }
}

void showVoltage() {
  if (isShowVoltage) {
    // Serial.print("igniterVoltage: ");
    // Serial.print(igniterVoltage, 2);
    // Serial.print(" | valve1Voltage: ");
    // Serial.print(valve1Voltage, 2);
    // Serial.print(" | valve2Voltage: ");
    // Serial.print(valve2Voltage, 2);
    // Serial.print(" | pumpVoltage: ");
    // Serial.println(pumpVoltage, 2);
  }
}

void runIginter() {
  if (isRunIgniter) {
    analogWrite(IGNITER_TRIGGER_PIN, IgniterVoltage);
  } else {
    analogWrite(IGNITER_TRIGGER_PIN, 0);
  }
}

void runValve() {
  // if (isRunValve1)
  // {
  //   analogWrite(VALVE1_TRIGGER_PIN, 255);
  // }
  // else
  // {
  //   analogWrite(VALVE1_TRIGGER_PIN, 0);
  // }

  if (isRunValve2) {
    analogWrite(VALVE2_TRIGGER_PIN, 255);
  } else {
    analogWrite(VALVE2_TRIGGER_PIN, 0);
  }
}

void runPump() {
  int throtlePercent;
  if (isRunPump) {
    analogWrite(PUMP_TRIGGER_PIN, 255);

    if (isIdle) {
      if (RPM_Value < Max_Engine_Rpm) {
        if (throtlePercent >= 0) {
          throtlePercent = map(CH3_WIDTH, 0, 180, pumpStartUpPercentRaw, 100);
        } else {
          throtlePercent = pumpStartUpPercent;
        }
        pumpSpeedPercent = pumpStartUpPercent;
        pumpSpeed = map(pumpSpeedPercent, 0, 100, 0, 255);

        analogWrite(PUMP_PWM_PIN, pumpSpeed);

        //Serial.println(pumpSpeed);
      } else {
        if (pumpSpeedPercent > pumpMaxPercent) {
          pumpSpeedPercent--;
        }

        pumpSpeed = map(pumpSpeedPercent, 0, 100, 0, 255);
        analogWrite(PUMP_PWM_PIN, pumpSpeed);
      }
    } else {
      pumpSpeed = map(pumpSpeedPercent, 0, 100, 0, 255);
      analogWrite(PUMP_PWM_PIN, pumpSpeed);
      //Serial.println("3");
    }
  } else {
    analogWrite(PUMP_TRIGGER_PIN, 0);
    analogWrite(PUMP_PWM_PIN, 0);
    //Serial.println("4");
  }
}

void runStartMotor() {
  if (isRunStartMotor) {
    motorSpeed = map(motorSpeedPercent, 0, 100, 68, 180);
    STARTER_MOTOR.write(motorSpeed);
  } else {
    STARTER_MOTOR.write(0);
  }
}

void controlRPM(int targetRpm) {
  static unsigned long timer;

  if (updateTargetRPM == false) {
    timer = millis();
    updateTargetRPM = true;
  }

  if (updateTargetRPM && ((millis() - timer) > 250)) {
    if (RPM_Value < targetRpm && motorSpeedPercent < 100) {
      motorSpeedPercent = motorSpeedPercent + speedUpdateResolution;
    } else if (RPM_Value > targetRpm && motorSpeedPercent > 0) {
      motorSpeedPercent = motorSpeedPercent - speedUpdateResolution;
    }
    updateTargetRPM = false;
  }
}

void runEngine() {
  if (!isSafeLocked) {
    if (isSafeLocked != prevSafeState) {
      Serial.println("Safe Mode Deactivated");
    }

    startUp();
    prevSafeState = isSafeLocked;
  } else if (isSafeLocked && MAX_Temperature < Cooling_Temperature) {
    if (isSafeLocked != prevSafeState) {
      Serial.println("Safe Mode Activated");
    }

    repeatCount = 0;

    shutdown();
    prevSafeState = isSafeLocked;
  } else if (isSafeLocked && MAX_Temperature >= Cooling_Temperature) {
    if (isSafeLocked != prevSafeState) {
      Serial.println("Safe Mode Activated");
    }

    repeatCount = 0;

    if (MAX_Temperature >= Cooling_Temperature && isAfterShutdown) {
      isRunStartMotor = true;
      controlRPM(Cooling_Rpm);
    }
  }
}

void startUp() {
  static unsigned long timer;

  if ((updatePhase == false) && (Phase1 == false) && (Phase2 == false) && (Phase3 == false)) {
    timer = millis();
    updatePhase = true;
    Serial.println("Phase 0 Initiate");
  }

  if ((updatePhase == true) && (Phase1 == false) && (Phase2 == false) && (Phase3 == false)) {
    if ((millis() - timer) <= Phase0_Time) {
      PHASE0();
    } else {
      updatePhase = false;
      Phase1 = true;
      Serial.println("Phase 0 Done");

      Serial.print(isRunStartMotor);
      Serial.print("/");
      Serial.println(motorSpeedPercent);
    }
  }

  if ((updatePhase == false) && (Phase1 == true)) {
    timer = millis();
    updatePhase = true;
    Serial.println("Phase 1 Initiate");
  }

  if ((updatePhase == true) && (Phase1 == true)) {
    if ((millis() - timer) <= Phase1_Time) {
      PHASE1();
    } else {
      updatePhase = false;
      Phase1 = false;
      Phase2 = true;

      Serial.println("Phase 1 Done");

      Serial.print(isRunStartMotor);
      Serial.print("/");
      Serial.println(motorSpeedPercent);
    }
  }

  if ((updatePhase == false) && (Phase2 == true)) {
    timer = millis();
    updatePhase = true;
    Serial.println("Phase 2 Initiate");
  }

  if ((updatePhase == true) && (Phase2 == true)) {
    if ((millis() - timer) <= Phase2_Time) {
      PHASE2();
    } else {
      updatePhase = false;
      Phase2 = false;
      Phase3 = true;

      Serial.println("Phase 2 Done");

      Serial.print(isRunStartMotor);
      Serial.print("/");
      Serial.println(motorSpeedPercent);
    }
  }

  if ((updatePhase == false) && (Phase3 == true)) {
    timer = millis();
    updatePhase = true;
    Serial.println("Phase 3 Initiate");
  }

  if ((updatePhase == true) && (Phase3 == true)) {
    if ((millis() - timer) <= Phase3_Time) {
      PHASE3();
    } else {
      if (isRetry) {
        retry();
        updatePhase = false;
        Phase1 = false;
        Phase2 = false;
        Phase3 = false;
      }
    }
  }
}

void shutdown() {
  isRunStartMotor = false;
  motorSpeedPercent = 0;

  isRunIgniter = false;

  isRunPump = false;
  pumpSpeedPercent = 0;

  isRunValve1 = false;
  isRunValve2 = false;

  isRun = false;
  isIdle = false;

  updatePhase = false;
  Phase1 = false;
  Phase2 = false;
  Phase3 = false;

  isRetry = false;
}

void retry() {
  if (repeatCount < setRepeatNumber) {
    repeatCount++;
    isRetry = false;
  } else {
    isSafeLocked = true;
    isAfterShutdown = true;

    Serial.println("Safe Mode Activated");
  }
}
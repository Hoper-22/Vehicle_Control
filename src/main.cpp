#include <Arduino.h>
#include <Servo.h>
#include <Adafruit_NeoPixel.h>
#include <DHT.h>

// [1] 하드웨어 핀 및 기본 설정
// 방향지시등: 왼쪽 D2/D3, 오른쪽 D4/D7 (배열 순서가 비트 마스크 순서와 동일)
const uint8_t LED[4] = {2, 3, 4, 7};
// 버튼 1~4: D10~D13, 내부 풀업 저항 사용
const uint8_t BUTTON[4] = {10, 11, 12, 13};
// TB6612FNG의 AIN1/AIN2, 수동 부저, 서보 신호 핀
const uint8_t AIN1 = 5, AIN2 = 6, BUZZER_PIN = 8, SERVO_PIN = 9;
// 가변저항, 조도센서, 초음파 TRIG/ECHO 핀
const uint8_t POT_PIN = A0, LDR_PIN = A1, TRIG_PIN = A2, ECHO_PIN = A3;
// NeoPixel DIN, DHT22 DATA 핀 및 LED 개수
const uint8_t NEO_PIN = A4, DHT_PIN = A5, LED_COUNT = 16;
// 서보 각도 제한(도), 가변저항의 정지 구간(ADC 0~4)
const uint8_t SERVO_LEFT = 10, SERVO_RIGHT = 170, POT_DEAD_ZONE = 4;
// Active LOW: LOW 출력 시 방향지시등 점등
const bool LED_ACTIVE_LOW = true;
// 전원 연결 직후 NeoPixel 초록색 점등 테스트 여부
const bool NEO_STARTUP_TEST = true;
// 부저 주파수(Hz), 간헐 경고음의 점등 시간(ms)
const uint16_t BUZZER_FREQ = 2200, BUZZER_ON_TIME = 70;
// 10cm 미만 제동, 12cm 이상 제동 해제(히스테리시스)
const float MOTOR_STOP_DISTANCE = 10.0f, MOTOR_RESUME_DISTANCE = 12.0f;
// NeoPixel 자동 밝기 범위(0~255 중 20~180)
const uint8_t BRIGHTNESS_MIN = 20, BRIGHTNESS_MAX = 180;
// 온도-색상 변환 범위: 15도 이하 파란색, 35도 이상 빨간색
const float TEMP_MIN = 15.0f, TEMP_MAX = 35.0f;
// 버튼 디바운싱, 가변저항 측정, 모터 방향 전환 대기 시간(ms)
const uint32_t BUTTON_INTERVAL = 30, MOTOR_INTERVAL = 20, MOTOR_REVERSE_DELAY = 350;
// 초음파 측정 주기(ms), ECHO 최대 대기 시간(us)
const uint32_t ULTRASONIC_INTERVAL = 60, ULTRASONIC_TIMEOUT = 25000;
// 온습도 측정, NeoPixel 갱신, 초기 점등 테스트 시간(ms)
const uint32_t DHT_INTERVAL = 2000, NEO_INTERVAL = 100, NEO_TEST_TIME = 1000;
// PING 연결 유효 시간, 수신 중 패킷 폐기 시간(ms)
const uint32_t HEARTBEAT_TIMEOUT = 1500, RX_TIMEOUT = 100;
// 패킷 시작/종료 바이트, 최대 DATA 길이
const uint8_t STX = 0x02, ETX = 0x03, MAX_DATA = 32;
// NACK 오류 코드: 미정의 명령, 길이 오류, 값 오류, 모드 오류
const uint8_t UNKNOWN_CMD = 1, INVALID_LEN = 2, INVALID_PARAM = 3, INVALID_MODE = 4;
// NACK 오류 코드: 장애물 제한, 정지 상태, 준비 조건 미충족
const uint8_t SAFETY_BLOCK = 5, EMERGENCY_STOP = 6, NOT_READY = 7;

// [2] 장치 객체 및 상태 변수
// 서보모터, DHT22, 16개 GRBW 800kHz NeoPixel 객체
Servo servoMotor;
DHT dht(DHT_PIN, DHT22);
Adafruit_NeoPixel ring(LED_COUNT, NEO_PIN, NEO_GRBW + NEO_KHZ800);

// 버튼 원시 입력, 디바운싱 완료 상태, 초기 해제 확인 여부
bool buttonRaw[4], buttonStable[4], buttonReady[4];
// 각 버튼의 마지막 원시 입력 변경 시각(ms)
uint32_t buttonTime[4];
// 방향지시등 모드(0:OFF, 1:LEFT, 2:RIGHT), 단계(0~3), 점등 마스크
uint8_t turnMode = 0, turnStep = 0, ledMask = 0;
// 왼쪽: 02→03→01→00, 오른쪽: 04→0C→08→00 (논리 점등 비트)
const uint8_t leftPattern[4] = {2, 3, 1, 0}, rightPattern[4] = {4, 12, 8, 0};
// 방향지시등 단계 간격(ms), 서보 1도당 명령 간격(ms)
uint16_t turnPeriod = 150, servoInterval = 20;
// 방향지시등 및 서보의 마지막 갱신 시각
uint32_t lastTurn = 0, lastServo = 0;
// 현재 명령 각도와 목표 각도; 실제 각도 센서 측정값은 아님
uint8_t servoPosition = SERVO_RIGHT, servoTarget = SERVO_RIGHT;
// 모터 모드(0:LOCAL, 1:PC), 방향(0:정, 1:역), PC 요청/선택 요청/출력 PWM
uint8_t motorMode = 0, motorDirection = 0, pcPWM = 0, requestedPWM = 0, motorPWM = 0;
// 방향 전환 대기, 장애물 제동, 전기적 제동 여부
bool motorWaiting = false, motorBlocked = false, motorBraking = false;
// 긴급 정지 래치, 통신 타임아웃 래치, LOCAL 가변저항 영점 확인 여부
bool emergency = false, linkStopped = false, localArmed = false;
// 가변저항 마지막 측정, 방향 전환 시작, 마지막 PING 시각
uint32_t lastMotor = 0, reverseStart = 0, lastPing = 0;
// 유효한 PING을 한 번이라도 받았는지 표시
bool pingSeen = false;
// 가변저항 및 조도센서 원시 ADC 값(0~1023), 필터링하지 않음
uint16_t potValue = 0, lightValue = 0;
// 거리(cm, -1: ECHO 없음), 온도(도 C), 습도(%)
float distance = -1, temperature = 0, humidity = 0;
// 초음파 측정 시도 여부, DHT 정상 여부와 측정 시도 여부
bool distanceChecked = false, dhtValid = false, dhtAttempted = false;
// 센서/NeoPixel 갱신 및 초기 테스트 시각
uint32_t lastUltrasonic = 0, lastDHT = 0, lastNeo = 0, neoStart = 0;
// 부저 출력, 간헐 경고, PC 테스트 상태
bool buzzerOn = false, buzzerPulsing = false, buzzerTest = false;
// 경고음 주기 시작 및 부저 테스트 시작 시각
uint32_t buzzerStart = 0, buzzerTestStart = 0;
// 부저 테스트 지속 시간(ms)
uint16_t buzzerTestDuration = 0;
// NeoPixel 모드(0:AUTO, 1:MANUAL)
uint8_t neoMode = 0;
// 초기 초록색 테스트 진행 여부
bool neoTesting = NEO_STARTUP_TEST;
// 현재 표시값 및 수동 설정값: [점등 개수, R, G, B, W, 밝기]
uint8_t neo[6] = {0, 0, 0, 0, 0, 0}, manualNeo[6] = {0, 0, 0, 0, 0, 0};
// NeoPixel 표시 갱신 필요 여부
bool neoDirty = true;
// STATUS 자동 전송 여부 및 간격/마지막 전송 시각
bool streamEnabled = false;
uint16_t streamInterval = 200;
uint32_t lastStream = 0;

// [3] UART 응답 버퍼, 이벤트 큐, 수신 파서 상태
// 최대 32바이트 DATA를 담는 단일 응답 구조체
struct Packet {
  uint8_t cmd, len, data[MAX_DATA];
};
// 아직 송신하지 못한 명령 응답을 한 개 보관
Packet response;
bool responsePending = false;
// 이벤트는 최대 5바이트 DATA를 사용한다.
struct Event {
  uint8_t cmd, len, data[5];
};
// 12개 이벤트를 저장하는 원형 큐; evHead는 읽기 위치, evCount는 저장 개수
Event events[12];
uint8_t evHead = 0, evCount = 0;
// 수신 상태: 0=STX, 1=CMD, 2=LEN, 3=DATA, 4=ETX 대기
// rxPos는 현재까지 받은 DATA 바이트 수
uint8_t rxState = 0, rxCmd = 0, rxLen = 0, rxPos = 0, rxData[MAX_DATA];
// 마지막으로 바이트를 받은 시각(ms)
uint32_t rxLast = 0;

// [4] UART 데이터 인코딩 및 상태 패킷 구성
// 16비트 값을 하위 바이트부터 기록한다(Little Endian).
void put16(uint8_t* p, uint16_t n) {
  p[0] = n & 255;
  p[1] = n >> 8;
}
// 두 바이트를 Little Endian 16비트 정수로 복원한다.
uint16_t get16(const uint8_t* p) {
  return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}
// 거리(cm)를 10배 후 반올림하여 0.1cm 단위로 전송한다. ECHO 없음은 FFFF.
uint16_t distanceWord() {
  return distance < 0 ? 0xFFFF : uint16_t(round(distance * 10));
}
// PING 수신 이력이 있고 마지막 PING 이후 1500ms 미만이면 연결 유효
bool linkOK() {
  return pingSeen && millis() - lastPing < HEARTBEAT_TIMEOUT;
}
// 긴급 정지 또는 통신 타임아웃 래치가 있으면 정지 상태
bool halted() {
  return emergency || linkStopped;
}
// 시스템 상태 비트 마스크: bit0 장애물, bit1 긴급 정지, bit2 제동, bit3 부저,
// bit4 DHT 정상, bit5 ECHO 정상, bit6 링크 정지, bit7 방향 전환 대기
uint8_t flags() {
  return (motorBlocked ? 1 : 0) | (emergency ? 2 : 0) | (motorBraking ? 4 : 0) |
         (buzzerOn ? 8 : 0) | (dhtValid ? 16 : 0) | (distance >= 0 ? 32 : 0) |
         (linkStopped ? 64 : 0) | (motorWaiting ? 128 : 0);
}
// 버튼의 논리 상태를 bit0~3에 기록한다(LOW=눌림).
uint8_t buttonsMask() {
  uint8_t m = 0;
  for (uint8_t i = 0; i < 4; i++)
    if (buttonStable[i] == LOW)
      m |= 1 << i;
  return m;
}
// SENSOR_DATA(0xA0)용 10바이트 데이터 구성
void sensorData(uint8_t* p) {
  // [0~1] 거리 x10 (ECHO 없음: FFFF)
  put16(p, distanceWord());
  // [2~3] 가변저항 ADC
  put16(p + 2, potValue);
  // [4~5] 조도센서 ADC
  put16(p + 4, lightValue);
  // [6~7] 온도 x10, 부호 있는 16비트 값의 비트 패턴 사용(오류: 8000)
  put16(p + 6, dhtValid ? uint16_t(int16_t(round(temperature * 10))) : 0x8000);
  // [8~9] 습도 x10 (오류: FFFF)
  put16(p + 8, dhtValid ? uint16_t(round(humidity * 10)) : 0xFFFF);
}
// STATUS(0xB0)용 전체 상태 32바이트 구성
void statusData(uint8_t* p) {
  // [0~4] 플래그, 방향지시등 모드, LED 마스크, 점등 간격
  p[0] = flags();
  p[1] = turnMode;
  p[2] = ledMask;
  put16(p + 3, turnPeriod);
  // [5~8] 서보 현재/목표 명령 각도 및 이동 간격
  p[5] = servoPosition;
  p[6] = servoTarget;
  put16(p + 7, servoInterval);
  // [9~14] 모터 모드, 방향, 요청 PWM, 출력 PWM, 부저 테스트, NeoPixel 모드
  p[9] = motorMode;
  p[10] = motorDirection;
  p[11] = requestedPWM;
  p[12] = motorPWM;
  p[13] = buzzerTest;
  p[14] = neoMode;
  // [15~24] SENSOR_DATA와 동일한 센서 데이터 10바이트
  sensorData(p + 15);
  // [25~30] NeoPixel 개수, R, G, B, W, 밝기(색상은 밝기 적용 전)
  for (uint8_t i = 0; i < 6; i++)
    p[25 + i] = neo[i];
  // [31] 버튼 상태 비트 마스크
  p[31] = buttonsMask();
}
// [5] UART 송신 및 이벤트 관리
// 프레임 전체를 담을 송신 버퍼 공간이 있을 때만 전송한다.
bool sendFrame(uint8_t cmd, uint8_t len, const uint8_t* p) {
  if (Serial.availableForWrite() < len + 4)
    return false;
  // 최대 프레임 크기 = DATA 32 + 헤더 3 + ETX 1 = 36바이트
  uint8_t b[36];
  b[0] = STX;
  b[1] = cmd;
  b[2] = len;
  // LEN만큼 DATA 복사 후 ETX를 붙인다. DATA 내부의 02/03은 그대로 전송.
  for (uint8_t i = 0; i < len; i++)
    b[3 + i] = p[i];
  b[3 + len] = ETX;
  // 문자열 대신 실제 바이너리 바이트를 UART로 전송한다.
  Serial.write(b, len + 4);
  return true;
}
// 응답 버퍼에 데이터 복사 후 송신 대기로 표시한다.
void reply(uint8_t cmd, uint8_t len, const uint8_t* p) {
  response.cmd = cmd;
  response.len = len;
  for (uint8_t i = 0; i < len; i++)
    response.data[i] = p[i];
  responsePending = true;
}
// ACK(0x80): 처리한 요청 CMD 1바이트
void ack(uint8_t cmd) {
  reply(0x80, 1, &cmd);
}
// NACK(0x81): 요청 CMD와 오류 코드 2바이트
void nack(uint8_t cmd, uint8_t err) {
  uint8_t p[2] = {cmd, err};
  reply(0x81, 2, p);
}
// 이벤트를 원형 큐에 추가한다.
void queueEvent(uint8_t cmd, uint8_t len, const uint8_t* p) {
  // 큐가 가득 차면 일반 이벤트는 버리고, 모터/제동 이벤트는 가장 오래된 항목을 제거하여 추가한다.
  if (evCount == 12) {
    if (cmd != 0x94 && cmd != 0x93)
      return;
    evHead = (evHead + 1) % 12;
    evCount--;
  }
  // 큐의 마지막 위치에 새로운 이벤트를 복사한다.
  Event& e = events[(evHead + evCount) % 12];
  e.cmd = cmd;
  e.len = len;
  for (uint8_t i = 0; i < len; i++)
    e.data[i] = p[i];
  evCount++;
}
// EVT_TURN(0x91): 방향지시등 모드, LED 비트 마스크
void eventTurn() {
  uint8_t p[2] = {turnMode, ledMask};
  queueEvent(0x91, 2, p);
}
// EVT_SERVO(0x92): 현재/목표 명령 각도, 이동 여부
void eventServo() {
  uint8_t p[3] = {servoPosition, servoTarget, uint8_t(servoPosition != servoTarget)};
  queueEvent(0x92, 3, p);
}
// EVT_MOTOR(0x93): 모드, 방향, 요청 PWM, 출력 PWM, 상태 플래그
void eventMotor() {
  uint8_t p[5] = {motorMode, motorDirection, requestedPWM, motorPWM, flags()};
  queueEvent(0x93, 5, p);
}
// EVT_BRAKE(0x94): 장애물 제동 여부와 거리 x10(LE)
void eventBrake() {
  uint8_t p[3] = {uint8_t(motorBlocked), 0, 0};
  put16(p + 1, distanceWord());
  queueEvent(0x94, 3, p);
}
// 송신 우선순위: 명령 응답 → 큐에 저장된 이벤트 → 주기적인 STATUS
void serviceTX() {
  // 응답을 먼저 전송하며, 공간이 부족하면 다음 loop에서 재시도한다.
  if (responsePending) {
    if (!sendFrame(response.cmd, response.len, response.data))
      return;
    responsePending = false;
  }
  // 이벤트는 큐에 들어간 순서대로 전송한다.
  while (evCount) {
    Event& e = events[evHead];
    if (!sendFrame(e.cmd, e.len, e.data))
      return;
    evHead = (evHead + 1) % 12;
    evCount--;
  }
  // 스트리밍 주기가 되면 STATUS를 전송한다. 버퍼 부족 시 해당 주기는 건너뛴다.
  uint32_t now = millis();
  if (streamEnabled && now - lastStream >= streamInterval) {
    lastStream = now;
    uint8_t p[32];
    statusData(p);
    sendFrame(0xB0, 32, p);
  }
}

// [6] 방향지시등 제어
// Active LOW 설정을 논리 점등 상태에서 실제 핀 전압으로 변환한다.
void writeLED(uint8_t pin, bool on) {
  digitalWrite(pin, (on != LED_ACTIVE_LOW) ? HIGH : LOW);
}
// 현재 모드와 단계에 따른 LED 마스크를 계산하고 4개 LED에 적용한다.
void showTurn() {
  ledMask = turnMode == 1 ? leftPattern[turnStep] : turnMode == 2 ? rightPattern[turnStep] : 0;
  for (uint8_t i = 0; i < 4; i++)
    writeLED(LED[i], ledMask & (1 << i));
  eventTurn();
}
// 새 모드를 지정한다. 동일 모드를 다시 요청하면 현재 반복 단계를 유지한다.
void setTurn(uint8_t mode) {
  if (turnMode == mode)
    return;
  turnMode = mode;
  turnStep = 0;
  lastTurn = millis();
  showTurn();
}
// millis()로 점등 간격을 확인하고 4단계 패턴을 반복한다.
void updateTurn() {
  uint32_t now = millis();
  if (turnMode && now - lastTurn >= turnPeriod) {
    lastTurn = now;
    turnStep = (turnStep + 1) % 4;
    showTurn();
  }
}
// [7] 서보모터 제어
// 목표 각도가 변경되면 갱신 시각을 초기화하고 이벤트를 등록한다.
void setServo(uint8_t target) {
  if (servoTarget == target)
    return;
  servoTarget = target;
  lastServo = millis();
  eventServo();
}
// 정지 래치가 없을 때 지정 간격마다 현재 명령 각도를 1도씩 목표로 이동한다.
void updateServo() {
  uint32_t now = millis();
  if (halted() || servoPosition == servoTarget || now - lastServo < servoInterval)
    return;
  lastServo = now;
  if (servoPosition < servoTarget)
    servoPosition++;
  else
    servoPosition--;
  // 서보에 명령 각도를 출력하고 목표 도달 시 이벤트를 등록한다.
  servoMotor.write(servoPosition);
  if (servoPosition == servoTarget)
    eventServo();
}
// [8] DC 모터 및 정지 제어
// AIN1/AIN2 모두 LOW: PWM 출력을 0으로 설정하고 구동을 정지한다.
void motorStop() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  motorPWM = 0;
  motorBraking = false;
}
// AIN1/AIN2 모두 HIGH: TB6612FNG 단락 제동(기존 PWMA/STBY HIGH 배선 기준).
void motorBrake() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, HIGH);
  motorPWM = 0;
  motorBraking = true;
}
// 가변저항 0~4는 정지, 5~1023은 PWM 1~255로 변환한다.
uint8_t localPWM() {
  return potValue <= POT_DEAD_ZONE ? 0 : uint8_t(map(potValue, POT_DEAD_ZONE + 1, 1023, 1, 255));
}
// 현재 제어 모드에 따라 가변저항 또는 PC PWM을 요청값으로 선택한다.
void refreshRequest() {
  requestedPWM = motorMode ? pcPWM : localPWM();
}
// 회전 방향이 바뀌면 즉시 제동하고 350ms 방향 전환 대기를 시작한다.
void setDirection(uint8_t direction) {
  if (direction == motorDirection)
    return;
  motorBrake();
  motorDirection = direction;
  motorWaiting = true;
  reverseStart = millis();
  eventMotor();
}
// 긴급 정지 또는 통신 정지 상태를 래치한다.
// PC PWM 초기화, LOCAL 재시동 제한, 모터 제동, 서보 목표를 현재 명령 각도로 고정한다.
void stopLatch(bool timeout) {
  if (timeout)
    linkStopped = true;
  else
    emergency = true;
  pcPWM = 0;
  localArmed = false;
  refreshRequest();
  motorBrake();
  setServo(servoPosition);
  eventMotor();
}
// 가변저항 갱신, 통신 타임아웃 검사, 우선순위에 따른 모터 출력 결정
void updateMotor() {
  uint32_t now = millis();
  // 20ms마다 가변저항을 읽고 현재 모드의 요청 PWM을 갱신한다.
  if (now - lastMotor >= MOTOR_INTERVAL) {
    lastMotor = now;
    potValue = analogRead(POT_PIN);
    refreshRequest();
    // LOCAL 모드에서 가변저항이 한 번 영점 구간에 들어와야 구동을 허용한다.
    if (!motorMode && !halted() && potValue <= POT_DEAD_ZONE)
      localArmed = true;
  }
  // PC 모드에서 유효한 PING이 없으면 통신 정지 상태로 전환한다.
  if (motorMode && !linkStopped && !linkOK())
    stopLatch(true);
  // 출력 상태의 변화 여부를 이벤트 전송에 사용하기 위해 저장한다.
  bool oldBrake = motorBraking, oldWaiting = motorWaiting;
  bool oldRunning = motorPWM != 0;
  // 350ms가 지나면 방향 전환 대기를 해제한다.
  if (motorWaiting && now - reverseStart >= MOTOR_REVERSE_DELAY)
    motorWaiting = false;
  // 긴급/통신 정지, 장애물 제동, 방향 전환 대기 중에는 제동이 우선한다.
  if (halted() || motorBlocked || motorWaiting)
    motorBrake();
  // 거리 측정 시도 전, LOCAL 영점 확인 전, 요청 PWM 0일 때 구동하지 않는다.
  // 주의: distanceChecked는 측정 성공이 아니라 측정 시도 여부이다.
  else if (!distanceChecked || (!motorMode && !localArmed) || requestedPWM == 0)
    motorStop();
  else {
    // 제동 출력 해제 후 회전 방향에 맞는 핀에 PWM을 출력한다.
    if (motorBraking)
      motorStop();
    if (motorDirection == 0) {
      analogWrite(AIN2, 0);
      analogWrite(AIN1, requestedPWM);
    } else {
      analogWrite(AIN1, 0);
      analogWrite(AIN2, requestedPWM);
    }
    // 실제 적용한 PWM 명령값을 저장한다(RPM 실측값은 아님).
    motorPWM = requestedPWM;
    motorBraking = false;
  }
  // 제동, 방향 전환 대기 또는 구동/정지 상태가 달라지면 이벤트 등록
  if (oldBrake != motorBraking || oldWaiting != motorWaiting || oldRunning != (motorPWM != 0))
    eventMotor();
}
// [9] 물리 버튼 처리
// 내부 풀업으로 LOW가 눌림이며, 원시 입력이 30ms간 안정적일 때만 처리한다.
void updateButtons() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < 4; i++) {
    bool r = digitalRead(BUTTON[i]);
    // 원시 상태가 변할 때 디바운싱 시간을 다시 시작한다.
    if (r != buttonRaw[i]) {
      buttonRaw[i] = r;
      buttonTime[i] = now;
    }
    if (now - buttonTime[i] < BUTTON_INTERVAL)
      continue;
    // 부팅 후 버튼이 안정적으로 해제(HIGH)된 것을 먼저 확인한다.
    if (!buttonReady[i]) {
      if (r == HIGH) {
        buttonReady[i] = true;
        buttonStable[i] = HIGH;
      }
      continue;
    }
    // 안정 상태가 변한 경우에만 눌림/해제 이벤트를 등록한다.
    if (r == buttonStable[i])
      continue;
    buttonStable[i] = r;
    // EVT_BUTTON(0x90): 버튼 번호(1~4), 눌림 여부(0/1)
    uint8_t p[2] = {uint8_t(i + 1), uint8_t(r == LOW)};
    queueEvent(0x90, 2, p);
    // 실제 장치 동작은 버튼을 누른 순간에만 실행한다.
    if (r != LOW)
      continue;
    // 버튼 1/2: 좌우 방향지시등 토글, 버튼 3: 서보 좌우 이동,
    // 버튼 4: LOCAL 모드에서 모터 방향 반전(정지 래치가 있으면 서보/모터 제어 제한).
    if (i < 2)
      setTurn(turnMode == i + 1 ? 0 : i + 1);
    else if (i == 2 && !halted())
      setServo(servoTarget >= 90 ? SERVO_LEFT : SERVO_RIGHT);
    else if (i == 3 && !motorMode && !halted())
      setDirection(motorDirection ^ 1);
  }
}
// [10] 초음파 거리 측정 및 장애물 제동
// 60ms마다 TRIG에 10us 펄스를 보내고 ECHO의 HIGH 시간을 측정한다.
void updateUltrasonic() {
  uint32_t now = millis();
  if (now - lastUltrasonic < ULTRASONIC_INTERVAL)
    return;
  lastUltrasonic = now;
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  // 최대 25000us 기다린다. 시간 초과 시 pulseIn은 0을 반환한다.
  unsigned long t = pulseIn(ECHO_PIN, HIGH, ULTRASONIC_TIMEOUT);
  // 왕복 시간을 거리로 환산: 음속 0.0343cm/us를 곱한 뒤 2로 나눈다.
  distance = t ? t * 0.0343f / 2.0f : -1;
  distanceChecked = true;
  bool before = motorBlocked;
  // 10cm 미만에서 제동, 12cm 이상에서 해제한다.
  // 10~12cm 및 ECHO 없음에서는 기존 제동 상태를 유지한다.
  // 주의: ECHO 없음 자체가 새 제동을 발생시키지는 않는다.
  if (distance >= 0 && distance < MOTOR_STOP_DISTANCE)
    motorBlocked = true;
  else if (distance >= MOTOR_RESUME_DISTANCE)
    motorBlocked = false;
  if (motorBlocked)
    motorBrake();
  // 장애물 제동 상태가 변하면 EVT_BRAKE와 EVT_MOTOR를 등록한다.
  if (before != motorBlocked) {
    eventBrake();
    eventMotor();
  }
}
// [11] 부저 제어
// 출력 상태가 변할 때만 tone/noTone을 호출한다.
void setBuzzer(bool on) {
  if (on == buzzerOn)
    return;
  buzzerOn = on;
  if (on)
    tone(BUZZER_PIN, BUZZER_FREQ);
  else
    noTone(BUZZER_PIN);
}
// 거리 기반 경고음이 PC 부저 테스트보다 우선한다.
void updateBuzzer() {
  uint32_t now = millis();
  // 지정된 테스트 시간이 지나면 테스트를 종료한다.
  if (buzzerTest && now - buzzerTestStart >= buzzerTestDuration)
    buzzerTest = false;
  // 10cm 미만 또는 ECHO 없음 상태에서 기존 제동 유지 중이면 연속 경고음
  if ((distance >= 0 && distance < 10) || (distance < 0 && motorBlocked)) {
    buzzerPulsing = false;
    setBuzzer(true);
    return;
  }
  // 10~30cm: 거리 구간에 따라 150/300/500ms마다 70ms 동안 울린다.
  if (distance >= 10 && distance <= 30) {
    uint16_t period = distance < 15 ? 150 : distance < 20 ? 300 : 500;
    if (!buzzerPulsing || now - buzzerStart >= period) {
      buzzerStart = now;
      buzzerPulsing = true;
    }
    setBuzzer(now - buzzerStart < BUZZER_ON_TIME);
    return;
  }
  // 그 외 구간에서는 경고음 없이 PC 테스트 상태만 반영한다.
  buzzerPulsing = false;
  setBuzzer(buzzerTest);
}
// [12] DHT22 온습도 측정
// 측정 간격은 2000ms이며 UART 수신 도중에는 측정을 미룬다.
void updateDHT() {
  uint32_t now = millis();
  if (now - lastDHT < DHT_INTERVAL || Serial.available() || rxState)
    return;
  // PC 연결이 유효하면 응답 대기 중에만 측정하도록 제한한다.
  // DHT 라이브러리의 타이밍 처리와 UART 수신이 겹칠 가능성을 줄이기 위한 조건이다.
  if (linkOK() && !responsePending)
    return;
  lastDHT = now;
  // 온습도를 읽고 NaN 여부로 측정 성공을 판단한다.
  float h = dht.readHumidity(), t = dht.readTemperature();
  dhtAttempted = true;
  dhtValid = !isnan(h) && !isnan(t);
  // 정상 측정일 때만 최신 온습도 값을 저장한다.
  if (dhtValid) {
    humidity = constrain(h, 0.0f, 100.0f);
    temperature = t;
  }
}
// [13] NeoPixel 표시 제어
// RGBW 각 채널에 밝기(0~255)를 곱하여 실제 출력 색상을 계산한다.
void drawNeo(const uint8_t* p) {
  uint8_t r = uint16_t(p[1]) * p[5] / 255, g = uint16_t(p[2]) * p[5] / 255;
  uint8_t b = uint16_t(p[3]) * p[5] / 255, w = uint16_t(p[4]) * p[5] / 255;
  // 앞에서부터 지정된 개수만 점등하고 나머지는 소등한다.
  for (uint8_t i = 0; i < LED_COUNT; i++)
    ring.setPixelColor(i, i < p[0] ? ring.Color(r, g, b, w) : 0);
  // ring.show()를 호출해 LED에 색상 데이터를 전송한다.
  ring.show();
}
// 100ms마다 원시 조도값을 읽고 NeoPixel 표시 목표를 계산한다.
void updateNeo() {
  uint32_t now = millis();
  if (now - lastNeo < NEO_INTERVAL)
    return;
  lastNeo = now;
  // 조도 필터링 없이 ADC 값을 바로 사용한다.
  lightValue = analogRead(LDR_PIN);
  uint8_t p[6] = {0, 0, 0, 0, 0, 0};
  // 초기 초록색 점등 테스트가 1초 경과하면 종료한다.
  if (neoTesting && now - neoStart >= NEO_TEST_TIME) {
    neoTesting = false;
    neoDirty = true;
  }
  // MANUAL 모드에서는 PC가 지정한 6바이트 설정을 그대로 사용한다.
  if (neoMode) {
    for (uint8_t i = 0; i < 6; i++)
      p[i] = manualNeo[i];
    // AUTO 초기 테스트 중에는 16개 모두 초록색, 밝기 35로 설정한다.
  } else if (neoTesting) {
    p[0] = 16;
    p[2] = 255;
    p[5] = 35;
    // AUTO 정상 상태: 습도는 점등 개수, 온도는 빨강/파랑 비율로 변환한다.
  } else if (dhtValid) {
    p[0] = constrain(int(round(humidity * LED_COUNT / 100.0f)), 0, 16);
    float ratio = constrain((temperature - TEMP_MIN) / (TEMP_MAX - TEMP_MIN), 0.0f, 1.0f);
    p[1] = round(ratio * 255);
    p[3] = 255 - p[1];
    // 주변 조도 ADC가 높을수록 밝기 180→20으로 감소하도록 역방향 매핑한다.
    p[5] = map(lightValue, 0, 1023, BRIGHTNESS_MAX, BRIGHTNESS_MIN);
    // DHT 측정 실패 시 첫 LED 하나를 주황색으로 표시한다.
  } else if (dhtAttempted) {
    p[0] = 1;
    p[1] = 255;
    p[2] = 77;
    p[5] = 50;
  }
  // 이전 표시와 비교해 값이 바뀌었을 때만 갱신 필요 상태로 표시한다.
  for (uint8_t i = 0; i < 6; i++)
    if (p[i] != neo[i])
      neoDirty = true;
  if (!neoDirty)
    return;
  // 수신 대기 또는 응답 대기 중이면 NeoPixel 전송을 미뤄 UART 간섭을 줄인다.
  if (Serial.available() || rxState || responsePending)
    return;
  // 표시값을 저장하고 링을 갱신한 뒤 변경 플래그를 해제한다.
  for (uint8_t i = 0; i < 6; i++)
    neo[i] = p[i];
  drawNeo(neo);
  neoDirty = false;
}

// [14] PC 명령어 처리 (16종)
// c: CMD, n: DATA 길이, p: DATA 배열
// 먼저 CMD별 LEN을 검증하고 나서 파라미터/모드/안전 조건을 검사한다.
void handleCommand(uint8_t c, uint8_t n, const uint8_t* p) {
  uint8_t expected = 0;
  switch (c) {
  // DATA가 없는 명령: PING, GET_STATUS, MOTOR_STOP, MOTOR_RESUME, SENSOR_READ
  case 0x01:
  case 0x02:
  case 0x32:
  case 0x34:
  case 0x60:
    expected = 0;
    break;
  // DATA 1바이트 명령: 방향지시등, 서보 각도, PWM, 모터 방향/모드, NeoPixel 모드
  case 0x10:
  case 0x20:
  case 0x30:
  case 0x31:
  case 0x33:
  case 0x50:
    expected = 1;
    break;
  // DATA 2바이트 명령: 방향지시등 간격, 서보 이동 간격, 부저 테스트 시간
  case 0x11:
  case 0x21:
  case 0x40:
    expected = 2;
    break;
  // NEO_SET: 개수, R, G, B, W, 밝기의 6바이트
  case 0x51:
    expected = 6;
    break;
  // SENSOR_STREAM: 종료는 1바이트, 시작은 3바이트 구조
  case 0x61:
    if (n != 1 && n != 3) {
      nack(c, INVALID_LEN);
      return;
    }
    expected = n;
    break;
  // 정의되지 않은 CMD는 NACK(UNKNOWN_CMD)로 응답한다.
  default:
    nack(c, UNKNOWN_CMD);
    return;
  }
  // CMD에 맞지 않는 LEN이면 명령을 실행하지 않는다.
  if (n != expected) {
    nack(c, INVALID_LEN);
    return;
  }
  // 첫 바이트 및 첫 두 바이트의 LE 정수값을 편의 변수로 저장한다.
  uint8_t v = n ? p[0] : 0;
  uint16_t w = n >= 2 ? get16(p) : 0;
  switch (c) {
  // 0x01 PING: 마지막 연결 확인 시각을 갱신하고 ACK 반환
  case 0x01:
    lastPing = millis();
    pingSeen = true;
    break;
  // 0x02 GET_STATUS: 32바이트 STATUS(0xB0)를 반환하며 별도 ACK는 생략
  case 0x02: {
    uint8_t b[32];
    statusData(b);
    reply(0xB0, 32, b);
    return;
  }
  // 0x10 TURN_SET: 0=소등, 1=왼쪽, 2=오른쪽
  case 0x10:
    if (v > 2) {
      nack(c, INVALID_PARAM);
      return;
    }
    setTurn(v);
    break;
  // 0x11 TURN_PERIOD: 50~5000ms의 단계별 점등 간격 설정
  case 0x11:
    if (w < 50 || w > 5000) {
      nack(c, INVALID_PARAM);
      return;
    }
    turnPeriod = w;
    break;
  // 0x20 SERVO_SET: 10~170도 목표 각도 지정. 정지 상태에서는 거부.
  case 0x20:
    if (v < SERVO_LEFT || v > SERVO_RIGHT) {
      nack(c, INVALID_PARAM);
      return;
    }
    if (halted()) {
      nack(c, EMERGENCY_STOP);
      return;
    }
    setServo(v);
    break;
  // 0x21 SERVO_SPEED: 1도당 이동 간격 10~100ms 설정
  case 0x21:
    if (w < 10 || w > 100) {
      nack(c, INVALID_PARAM);
      return;
    }
    servoInterval = w;
    break;
  // 0x30 MOTOR_SPEED: PC 모드에서 PWM 0~255 지정
  case 0x30:
    // LOCAL 모드에서는 PC PWM 명령을 거부한다.
    if (!motorMode) {
      nack(c, INVALID_MODE);
      return;
    }
    // 0이 아닌 PWM은 정지 래치, 장애물, 통신/초음파 측정 준비 조건을 검사한다.
    if (v && halted()) {
      nack(c, EMERGENCY_STOP);
      return;
    }
    if (v && motorBlocked) {
      nack(c, SAFETY_BLOCK);
      return;
    }
    if (v && (!linkOK() || !distanceChecked)) {
      nack(c, NOT_READY);
      return;
    }
    // 검증이 끝나면 PC 요청 PWM을 저장하고 모터 상태 이벤트를 등록한다.
    pcPWM = v;
    refreshRequest();
    if (!v && !motorBlocked && !halted() && !motorWaiting)
      motorStop();
    eventMotor();
    break;
  // 0x31 MOTOR_DIR: 0=정방향, 1=역방향. PC 모드 및 정지 래치 확인.
  case 0x31:
    if (v > 1) {
      nack(c, INVALID_PARAM);
      return;
    }
    if (!motorMode) {
      nack(c, INVALID_MODE);
      return;
    }
    if (halted()) {
      nack(c, EMERGENCY_STOP);
      return;
    }
    setDirection(v);
    break;
  // 0x32 MOTOR_STOP: 긴급 정지 래치 설정 및 즉시 제동
  case 0x32:
    stopLatch(false);
    break;
  // 0x33 MOTOR_MODE: 0=LOCAL, 1=PC. PC 전환에는 유효한 PING 필요.
  case 0x33:
    if (v > 1) {
      nack(c, INVALID_PARAM);
      return;
    }
    if (v && !linkOK()) {
      nack(c, NOT_READY);
      return;
    }
    // 모드 변경 시 PC PWM과 LOCAL 영점 확인 상태를 초기화한다.
    if (v != motorMode) {
      motorMode = v;
      pcPWM = 0;
      localArmed = false;
      refreshRequest();
      if (halted() || motorBlocked || motorWaiting)
        motorBrake();
      else
        motorStop();
      eventMotor();
    }
    break;
  // 0x34 MOTOR_RESUME: 긴급/통신 정지 래치 해제 요청
  case 0x34:
    // 장애물 제동 중에는 해제 요청을 거부한다.
    if (motorBlocked) {
      nack(c, SAFETY_BLOCK);
      return;
    }
    // 현재 가변저항을 다시 읽고 모드에 따른 재가동 준비 조건을 확인한다.
    potValue = analogRead(POT_PIN);
    refreshRequest();
    // LOCAL: 가변저항이 영점 구간이어야 함. PC: PWM 0 및 유효한 PING 필요.
    // 두 모드 모두 초음파 측정 시도 이력이 필요하다.
    if (!distanceChecked || (!motorMode && potValue > POT_DEAD_ZONE) ||
        (motorMode && (pcPWM || !linkOK()))) {
      nack(c, NOT_READY);
      return;
    }
    // 정지 래치를 해제하고 출력을 정지 상태로 유지한다(방향 전환 대기 중에는 제동).
    emergency = false;
    linkStopped = false;
    localArmed = !motorMode;
    if (motorWaiting)
      motorBrake();
    else
      motorStop();
    eventMotor();
    break;
  // 0x40 BUZZER_TEST: 0~1000ms 테스트 시간 설정(0이면 테스트 종료)
  case 0x40:
    if (w > 1000) {
      nack(c, INVALID_PARAM);
      return;
    }
    buzzerTest = w != 0;
    buzzerTestDuration = w;
    buzzerTestStart = millis();
    break;
  // 0x50 NEO_MODE: 0=AUTO, 1=MANUAL
  case 0x50:
    if (v > 1) {
      nack(c, INVALID_PARAM);
      return;
    }
    // MANUAL 진입 시 현재 표시값을 수동 설정의 초기값으로 복사한다.
    if (v != neoMode) {
      if (v)
        for (uint8_t i = 0; i < 6; i++)
          manualNeo[i] = neo[i];
      neoMode = v;
      neoTesting = false;
      neoDirty = true;
    }
    break;
  // 0x51 NEO_SET: 점등 개수 0~16, RGBW 및 밝기 각각 0~255
  case 0x51:
    if (v > 16) {
      nack(c, INVALID_PARAM);
      return;
    }
    // MANUAL 모드일 때만 수동 설정값을 받아들인다.
    if (!neoMode) {
      nack(c, INVALID_MODE);
      return;
    }
    for (uint8_t i = 0; i < 6; i++) {
      manualNeo[i] = p[i];
    }
    neoDirty = true;
    break;
  // 0x60 SENSOR_READ: 10바이트 SENSOR_DATA(0xA0) 반환, 별도 ACK 생략
  case 0x60: {
    uint8_t b[10];
    sensorData(b);
    reply(0xA0, 10, b);
    return;
  }
  // 0x61 SENSOR_STREAM: 전체 STATUS 자동 전송 켜기/끄기
  case 0x61:
    if (v > 1) {
      nack(c, INVALID_PARAM);
      return;
    }
    // OFF: [00], ON: [01, interval_L, interval_H] 구조만 허용한다.
    if ((v == 0 && n != 1) || (v == 1 && n != 3)) {
      nack(c, INVALID_LEN);
      return;
    }
    // 전송 간격은 100~65535ms이며 2바이트 정수로 받는다.
    if (v && get16(p + 1) < 100) {
      nack(c, INVALID_PARAM);
      return;
    }
    // 스트리밍 상태 및 간격을 갱신하고 새 주기를 시작한다.
    streamEnabled = v;
    if (v)
      streamInterval = get16(p + 1);
    lastStream = millis();
    break;
  }
  // 데이터 응답 명령을 제외한 정상 처리 명령에는 ACK(0x80) 반환
  ack(c);
}
// [15] UART 수신 상태 머신
// STX→CMD→LEN→DATA→ETX 순서로 파싱한다.
// 응답 버퍼가 비어 있을 때 다음 요청을 처리하여 기존 응답 덮어쓰기를 방지한다.
void serviceRX() {
  // 패킷 수신 중 마지막 바이트 이후 100ms 이상 지나면 수신 상태를 초기화한다.
  if (rxState && millis() - rxLast >= RX_TIMEOUT)
    rxState = 0;
  while (!responsePending && Serial.available()) {
    uint8_t b = Serial.read();
    rxLast = millis();
    switch (rxState) {
    // 상태 0: 시작 바이트 0x02를 기다린다.
    case 0:
      if (b == STX)
        rxState = 1;
      break;
    // 상태 1: CMD 1바이트 저장
    case 1:
      rxCmd = b;
      rxState = 2;
      break;
    // 상태 2: LEN 저장. 32 초과는 폐기, 0이면 ETX 대기로 바로 이동한다.
    case 2:
      rxLen = b;
      rxPos = 0;
      rxState = b > MAX_DATA ? 0 : b ? 3 : 4;
      break;
    // 상태 3: LEN만큼 DATA 수신. DATA의 0x02/0x03도 일반 값으로 처리한다.
    case 3:
      rxData[rxPos++] = b;
      if (rxPos == rxLen)
        rxState = 4;
      break;
    // 상태 4: ETX가 맞으면 명령 처리, 아니면 폐기(새 STX인 경우 재동기화).
    case 4:
      rxState = 0;
      if (b == ETX)
        handleCommand(rxCmd, rxLen, rxData);
      else if (b == STX)
        rxState = 1;
      break;
    }
  }
}
// [16] 초기화
// 전원 투입/리셋 시 한 번 실행한다.
void setup() {
  // 방향지시등은 소등 상태를 먼저 설정하고, 버튼은 내부 풀업 입력으로 초기화한다.
  for (uint8_t i = 0; i < 4; i++) {
    writeLED(LED[i], false);
    pinMode(LED[i], OUTPUT);
    pinMode(BUTTON[i], INPUT_PULLUP);
    buttonRaw[i] = buttonStable[i] = digitalRead(BUTTON[i]);
    // 부팅 시 눌려 있는 버튼이 동작을 일으키지 않도록 초기 해제를 기다린다.
    buttonReady[i] = false;
    buttonTime[i] = millis();
  }
  // 모터 출력 핀을 LOW로 준비하여 초기 구동을 방지한다.
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  motorStop();
  // 부저, 초음파 센서 및 아날로그 입력 초기화
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  pinMode(POT_PIN, INPUT);
  pinMode(LDR_PIN, INPUT);
  // 초기 ADC 측정값을 저장하고 모터 요청값을 갱신한다.
  potValue = analogRead(POT_PIN);
  lightValue = analogRead(LDR_PIN);
  refreshRequest();
  // 서보모터를 초기 오른쪽 각도(170도)로 설정한다.
  servoMotor.attach(SERVO_PIN);
  servoMotor.write(SERVO_RIGHT);
  // PC와 동일한 9600bps(기본 8N1) UART 설정. 디버그 문자열은 전송하지 않는다.
  Serial.begin(9600);
  // DHT22 및 NeoPixel 초기화
  dht.begin();
  lastDHT = millis();
  ring.begin();
  ring.clear();
  ring.show();
  // NeoPixel 초기 테스트 시작 시각 및 즉시 측정 가능한 초기 시각 설정
  neoStart = millis();
  lastUltrasonic = millis() - ULTRASONIC_INTERVAL;
  lastNeo = millis() - NEO_INTERVAL;
}
// [17] 메인 반복 루프
// 각 기능을 짧게 반복 호출하면서 millis() 기반으로 주기와 상태를 관리한다.
// 단, pulseIn/DHT/NeoPixel 라이브러리 호출은 실행 중 일부 대기 또는 인터럽트 제한이 발생할 수 있다.
void loop() {
  // UART 요청 처리 → 필요한 DHT 측정 → 응답 송신
  serviceRX();
  updateDHT();
  serviceTX();
  // 물리 입력 및 장치 상태 갱신: 방향지시등, 거리, 모터, 부저, 서보
  updateButtons();
  updateTurn();
  updateUltrasonic();
  updateMotor();
  updateBuzzer();
  updateServo();
  // 장치 갱신 이후에도 UART 수신/응답을 처리한다.
  serviceRX();
  updateDHT();
  serviceTX();
  // 조도 측정 및 NeoPixel 갱신 후 남은 송신 작업을 처리한다.
  updateNeo();
  serviceTX();
}

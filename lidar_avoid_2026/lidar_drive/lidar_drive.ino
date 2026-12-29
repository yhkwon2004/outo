/*
  lidar_drive.ino — 라이다 장애물 회피용 구동 스케치 (2026.12 추가)

  2024년 대회 스케치(WKU_ik/WKU_ik/mission/mission_stop_line222)와 핀 · 조향 문자가 같다.
  다른 점: 회피 판단을 아두이노의 초음파 mode 0~4가 아니라 노트북(run_lidar_mission.py)이
  라이다로 하고, 여기서는 받은 문자대로 핸들과 바퀴만 움직인다. 앞쪽 초음파 센서 두 개는
  마지막 안전장치(너무 가까우면 정지)로만 쓴다.

  받는 문자  'a'~'i' 조향(왼쪽→오른쪽, 'e' 직진) · 'j' 멈춤 · 'k' 멈춤 해제 · '1' 정지 · '2' 출발
  보내는 줄  P<가변저항 - middle>   예: P4   (100 ms마다)
*/
#include <Car_Library.h>

// ── 2024 스케치와 같은 핀 · 값 ─────────────────────────────────────────────
const int POT = A15;
const int H1 = 7, H2 = 6;              // 핸들 모터
const int L1 = 3, L2 = 2;              // 왼쪽 바퀴
const int R1 = 4, R2 = 5;              // 오른쪽 바퀴
const int FL_TRIG = 8, FL_ECHO = 9;    // 앞 왼쪽 초음파
const int FR_TRIG = 10, FR_ECHO = 11;  // 앞 오른쪽 초음파
const int MIDDLE = 120;
const int DRIVE_PWM = 110;
// 'a'~'i'마다 핸들이 머물 가변저항 값 (MIDDLE 기준) — check_direc 구간의 가운데
const int OFFSET[9] = {17, 14, 10, 7, 4, 1, -3, -6, -11};

// ── 예시 값 — 실제 차량에서 맞춘다 ─────────────────────────────────────────
const int DEADBAND = 1;                     // 목표와 이만큼 차이까지는 멈춰 둔다
const long US_STOP = 300, US_CLEAR = 400;   // 이보다 가까우면 정지 · 멀어지면 해제 [mm]
const int US_NEAR_N = 2, US_CLEAR_N = 3;    // 가깝다 · 비었다가 연속 이만큼 나와야 바꾼다
const unsigned long RX_TIMEOUT = 500;       // 노트북 신호가 이만큼 끊기면 정지 [ms]
const unsigned long PERIOD = 100;           // 초음파 · 보고 주기 [ms]

int target = OFFSET[4];
bool started = false, held = true, tooClose = false, linked = false;   // 'k'가 와야 풀린다
int nearCount = 0, clearCount = 0;
unsigned long lastRx = 0, lastTick = 0;

void setup() {
  Serial.begin(9600);
  pinMode(H1, OUTPUT); pinMode(H2, OUTPUT);
  pinMode(L1, OUTPUT); pinMode(L2, OUTPUT);
  pinMode(R1, OUTPUT); pinMode(R2, OUTPUT);
  pinMode(FL_TRIG, OUTPUT); pinMode(FL_ECHO, INPUT);
  pinMode(FR_TRIG, OUTPUT); pinMode(FR_ECHO, INPUT);
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c >= 'a' && c <= 'i') target = OFFSET[c - 'a'];
    else if (c == 'j') held = true;
    else if (c == 'k') held = false;
    else if (c == '1') { started = false; held = true; }
    else if (c == '2') started = true;
    else continue;                          // 모르는 문자는 신호로 치지 않는다
    linked = true;
    lastRx = millis();
  }
}

void steer() {
  int diff = target - (potentiometer_Read(POT) - MIDDLE);
  if (abs(diff) <= DEADBAND) { motor_hold(H1, H2); return; }
  if (diff > 0) motor_forward(H1, H2, 255);  // 값이 커지면 왼쪽
  else motor_backward(H1, H2, 255);
  delay(10);                                 // 2024 스케치와 같은 10 ms 끊어 돌리기
  motor_hold(H1, H2);
}

// 한쪽 센서에만 걸린 장애물에도 멈춘다. (2024 스케치는 두 값이 70 mm 안에서 같을 때만 믿었다)
void checkFront() {
  long l = ultrasonic_distance(FL_TRIG, FL_ECHO);
  long r = ultrasonic_distance(FR_TRIG, FR_ECHO);
  bool nearNow = (l > 0 && l < US_STOP) || (r > 0 && r < US_STOP);       // 0은 못 읽은 값
  bool clearNow = !(l > 0 && l <= US_CLEAR) && !(r > 0 && r <= US_CLEAR);
  nearCount = nearNow ? min(nearCount + 1, US_NEAR_N) : 0;
  clearCount = clearNow ? min(clearCount + 1, US_CLEAR_N) : 0;
  if (nearCount >= US_NEAR_N) tooClose = true;
  else if (clearCount >= US_CLEAR_N) tooClose = false;
}

void loop() {
  readSerial();
  unsigned long now = millis();
  if (now - lastTick >= PERIOD) {
    lastTick = now;
    checkFront();
    Serial.print('P');
    Serial.println(potentiometer_Read(POT) - MIDDLE);
  }
  bool alive = linked && millis() - lastRx < RX_TIMEOUT;
  if (alive) steer();
  else motor_hold(H1, H2);
  if (alive && started && !held && !tooClose) {
    motor_forward(L1, L2, DRIVE_PWM);
    motor_forward(R1, R2, DRIVE_PWM);
  } else {
    motor_hold(L1, L2);
    motor_hold(R1, R2);
  }
}

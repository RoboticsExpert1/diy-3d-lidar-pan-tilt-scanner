/*
  Pan-Tilt LiDAR scanner firmware
  ------------------------------------------------------------
  HW : Arduino Uno, 28BYJ-48 x2 + ULN2003 x2, VL53L0X (I2C)
  LIB: "VL53L0X" by Pololu (Arduino 라이브러리 매니저에서 설치)

  배선
    팬  ULN2003 IN1..IN4  -> D8, D9, D10, D11   (PORTB 0..3)
    틸트 ULN2003 IN1..IN4 -> D4, D5, D6, D7     (PORTD 4..7)
    VL53L0X SDA->A4, SCL->A5, VIN->5V, GND->GND
    ULN2003 +5V 는 별도 5V(2A 이상) 권장, GND 는 Uno 와 공통

  동작
    - Timer1 10 kHz 인터럽트에서 DDA 방식으로 두 축을 동시에 하프스텝 구동
    - 500 Hz 플래너가 사다리꼴 가감속 속도 프로파일 생성
    - 스캔: 팬은 좌우 왕복(가감속 구간은 스캔 범위 밖 마진에서 처리),
            틸트는 아주 느린 등속으로 계속 올라감 -> 두 모터 모두 계속 움직임
    - 측정 윈도우 동안 두 축이 모두 '등속(cruise)'이었던 샘플만 S 로 전송
    - 각 샘플의 각도 = 측정 시작 시점과 완료 시점 위치의 중간값
    - 여유 구간 = 가속 거리 + 백래시(3도) + 안정(1.5도): 측정 범위에 들어갈 땐
      기어 유격이 메워지고 출렁임이 가라앉은 등속 상태
    - 한 방향 스캔(uni=1): 팬이 + 방향으로 갈 때만 측정하고 - 방향은 빠르게 복귀.
      항상 기어의 같은 면이 물린 채 측정하므로 백래시와 측정 지연이 줄마다 번갈아
      어긋나지 않는다 (왕복 스캔의 지그재그 제거)

  시리얼 115200, 줄 단위
    PC->Arduino
      SCAN pmin pmax tmin tmax vpan_dps res_deg budget_us [uni]
      STOP | HOME | ZERO | MOVE pan_deg tilt_deg | INV pan tilt | BUDGET us | PING
    Arduino->PC
      P,pan,tilt,state,line           위치(스텝) 20 Hz
      S,line,pan2,tilt2,mm,status     유효 샘플 (pan2/tilt2 = 시작+끝 스텝 합)
      R,mm,status                     무효(가감속/정지) 샘플 - 빔 표시용
      T,period_us                     실측 측정 주기 (1 Hz)
      D                               스캔 완료
      I,text / E,text
*/
#include <Wire.h>
#include <VL53L0X.h>

// ---------------------------------------------------------------- 상수
const float STEPS_PER_REV = 4075.7728f;          // 28BYJ-48 하프스텝 (63.684:1)
const float SPD = STEPS_PER_REV / 360.0f;        // steps / deg
const float ACC_PAN = 1500.0f;                   // steps/s^2
const float ACC_TILT = 1500.0f;
const float V_FAST = 600.0f;                     // 이동용 속도 steps/s
const float V_MAX = 750.0f;                      // 절대 최대
const float PAN_LIMIT_DEG = 150.0f;   // 스캔 범위 한계
const float PAN_TRAVEL_DEG = 155.0f;  // 실제 이동 한계(가감속 마진 포함): 베이스 케이블 슬롯 브릿지 때문
const float TILT_MIN_DEG = -80.0f;
const float TILT_MAX_DEG = 90.0f;
const float BACKLASH_DEG = 3.0f;    // 여유 구간: 기어 유격이 메워질 거리
const float SETTLE_DEG = 1.5f;      // 여유 구간: 가속 뒤 출렁임이 가라앉을 거리
const uint32_t TICK_HZ = 10000UL;
const uint32_t PLAN_US = 2000UL;                 // 500 Hz
const int32_t STEP_ONE = 16777216L;              // 1 step (고정소수점 2^24)

VL53L0X laser;

// ---------------------------------------------------------------- 스텝 ISR
volatile int32_t posA[2] = {0, 0};   // 0 pan, 1 tilt
volatile int32_t incA[2] = {0, 0};   // 1/16777216 step per tick (아주 느린 틸트 속도까지 표현)
volatile int32_t accA[2] = {0, 0};
volatile uint8_t invA[2] = {0, 0};
volatile uint8_t enA[2] = {0, 0};

const uint8_t HALFSTEP[8] = {0b0001, 0b0011, 0b0010, 0b0110, 0b0100, 0b1100, 0b1000, 0b1001};

static inline void writeCoils(uint8_t axis, uint8_t nib) {
  if (axis == 0) PORTB = (PORTB & 0xF0) | (nib & 0x0F);
  else           PORTD = (PORTD & 0x0F) | ((nib & 0x0F) << 4);
}
static inline uint8_t phaseOf(uint8_t i) {
  int32_t p = invA[i] ? -posA[i] : posA[i];
  return HALFSTEP[p & 7];
}

ISR(TIMER1_COMPA_vect) {
  for (uint8_t i = 0; i < 2; i++) {
    int32_t a = accA[i] + incA[i];
    if (a >= STEP_ONE) {
      a -= STEP_ONE; posA[i]++;
      if (enA[i]) writeCoils(i, phaseOf(i));
    } else if (a <= -STEP_ONE) {
      a += STEP_ONE; posA[i]--;
      if (enA[i]) writeCoils(i, phaseOf(i));
    }
    accA[i] = a;
  }
}

int32_t readPos(uint8_t i) { noInterrupts(); int32_t p = posA[i]; interrupts(); return p; }
void setPos(uint8_t i, int32_t p) { noInterrupts(); posA[i] = p; accA[i] = 0; interrupts(); }
void setInc(uint8_t i, float v) {
  int32_t inc = (int32_t)(v * (float)STEP_ONE / (float)TICK_HZ);
  noInterrupts(); incA[i] = inc; interrupts();
}
void energize(uint8_t i, bool on) {
  noInterrupts();
  enA[i] = on;
  writeCoils(i, on ? phaseOf(i) : 0);
  interrupts();
}

// ---------------------------------------------------------------- 축 플래너
bool holdTilt = false;   // 2D 스캔 중에는 틸트 코일을 켜 둔다 (높이 고정)

struct Axis {
  float v = 0, vmax = V_FAST, acc = 1500;
  int32_t target = 0;
  bool active = false, cruise = false;
  uint32_t idleSince = 0;
};
Axis ax[2];

void moveTo(uint8_t i, int32_t target, float vmax) {
  ax[i].target = target;
  ax[i].vmax = constrain(vmax, 0.002f, V_MAX);
  if (!enA[i]) energize(i, true);
  ax[i].active = true;
}

void planAxis(uint8_t i, float dt) {
  Axis &A = ax[i];
  if (!A.active) {
    A.v = 0; A.cruise = false; setInc(i, 0);
    bool hold = (i == 1 && holdTilt);                                  // 2D: 틸트 높이 유지
    if (enA[i] && !hold && millis() - A.idleSince > 1500) energize(i, false);   // 발열 방지
    return;
  }
  int32_t p = readPos(i);
  float dist = (float)(A.target - p);
  float dir = dist >= 0 ? 1.0f : -1.0f;
  float crawl = min(30.0f, A.vmax);
  if (fabs(dist) <= 1.0f && fabs(A.v) <= crawl + A.acc * dt) {
    A.v = 0; A.active = false; A.cruise = false; setInc(i, 0); A.idleSince = millis();
    return;
  }
  float stopd = A.v * A.v / (2.0f * A.acc);
  bool toward = (A.v * dist) > 0;
  bool decel = toward && fabs(dist) <= stopd + fabs(A.v) * dt;
  float vdes = decel ? 0.0f : dir * A.vmax;
  float dv = A.acc * dt;
  if (A.v < vdes) A.v = min(A.v + dv, vdes); else A.v = max(A.v - dv, vdes);
  if (decel && fabs(A.v) < crawl) A.v = dir * crawl;
  A.cruise = !decel && fabs(A.v) >= A.vmax * 0.999f;
  setInc(i, A.v);
}

// ---------------------------------------------------------------- 스캔 상태
enum State : uint8_t { ST_IDLE = 0, ST_PREP = 1, ST_RUN = 2, ST_FINISH = 3, ST_MOVE = 4 };
State state = ST_IDLE;
int32_t sPmin, sPmax, sTmin, sTmax, sMargin;
float sVpan, sVtilt;
int16_t line = 0;
int8_t sweepDir = 1;
bool sUni = false;
bool s2D = false;      // 2D 모드: 틸트 고정, STOP 까지 좌우로 계속 훑기
bool badWindow = true;

int32_t deg2steps(float d) { return (int32_t)lround(d * SPD); }

// 정지 -> 거리 d[steps] 이동 -> 정지 에 걸리는 시간 (사다리꼴/삼각 속도)
float passTime(float d, float v, float a) {
  if (d >= v * v / a) return d / v + v / a;
  return 2.0f * sqrt(d / a);
}

// 지금 측정한 값을 점으로 써도 되는가: 스캔 중, 팬 등속, 틸트 등속(2D 는 틸트 정지), (한 방향이면) 측정 방향
bool measuring() {
  bool tiltOk = s2D ? !ax[1].active : ax[1].cruise;
  return state == ST_RUN && ax[0].cruise && tiltOk && (!sUni || sweepDir > 0);
}

void startScan(float pmin, float pmax, float tmin, float tmax, float vdps, float res, uint32_t budget, bool uni, bool twoD) {
  pmin = constrain(pmin, -PAN_LIMIT_DEG, PAN_LIMIT_DEG);
  pmax = constrain(pmax, -PAN_LIMIT_DEG, PAN_LIMIT_DEG);
  tmin = constrain(tmin, TILT_MIN_DEG, TILT_MAX_DEG);
  tmax = constrain(tmax, TILT_MIN_DEG, TILT_MAX_DEG);
  if (pmax <= pmin || (!twoD && tmax <= tmin) || res <= 0) { Serial.println(F("E,bad scan args")); return; }
  sVpan = constrain(vdps * SPD, 5.0f, V_MAX);
  ax[0].acc = ACC_PAN; ax[1].acc = ACC_TILT;
  sUni = uni;
  s2D = twoD;
  sMargin = (int32_t)(sVpan * sVpan / (2.0f * ACC_PAN)) + deg2steps(BACKLASH_DEG + SETTLE_DEG) + 3;
  sPmin = deg2steps(pmin) - sMargin;
  sPmax = deg2steps(pmax) + sMargin;
  // 팬 마진이 이동 한계를 넘으면 잘라냄 (그 구간은 등속이 아니므로 어차피 측정 안 됨)
  int32_t lim = deg2steps(PAN_TRAVEL_DEG);
  if (sPmin < -lim) sPmin = -lim;
  if (sPmax > lim) sPmax = lim;
  sTmin = deg2steps(tmin);
  sTmax = deg2steps(tmax);
  // 측정하는 줄 하나(한 방향이면 측정 + 복귀)에 걸리는 시간 동안 틸트가 res 만큼 올라가도록
  float d = (float)(sPmax - sPmin);
  float tSweep = passTime(d, sVpan, ACC_PAN);
  if (uni) tSweep += passTime(d, V_FAST, ACC_PAN);
  tSweep += 2.0f * PLAN_US * 1e-6f;          // 끝에서 다음 이동을 거는 데 걸리는 플래너 주기
  sVtilt = twoD ? 120.0f : (res * SPD) / tSweep;   // 2D: 유격만큼만 천천히 올라가 고정
  setBudget(budget);
  moveTo(0, sPmin, V_FAST);
  // 틸트도 아래에서 올라오며 시작: 유격이 메워진 뒤 측정 범위에 들어간다
  moveTo(1, sTmin - deg2steps(BACKLASH_DEG), V_FAST);
  state = ST_PREP;
  line = 0;
  Serial.print(F("I,scan uni=")); Serial.print(uni ? 1 : 0);
  Serial.print(F(" 2d=")); Serial.print(twoD ? 1 : 0);
  Serial.print(F(" vpan=")); Serial.print(sVpan);
  Serial.print(F(" vtilt=")); Serial.print(sVtilt, 3);
  Serial.print(F(" tsweep=")); Serial.println(tSweep, 2);
}

void stopAll() {
  for (uint8_t i = 0; i < 2; i++) {
    if (!ax[i].active) continue;
    int32_t p = readPos(i);
    float stopd = ax[i].v * ax[i].v / (2.0f * ax[i].acc);
    ax[i].target = p + (int32_t)(ax[i].v >= 0 ? stopd : -stopd);
  }
  state = ST_MOVE;
}

void planner(float dt) {
  holdTilt = s2D && state == ST_RUN;
  if (state == ST_PREP && !ax[0].active && !ax[1].active) {
    moveTo(1, sTmax, sVtilt);
    moveTo(0, sPmax, sVpan);
    sweepDir = 1;
    badWindow = true;
    state = ST_RUN;
  } else if (state == ST_RUN) {
    if (!s2D && !ax[1].active) {              // 틸트 끝 도달 -> 종료 (2D 는 STOP 까지 계속)
      state = ST_FINISH;
      moveTo(0, 0, V_FAST);
      moveTo(1, 0, V_FAST);
    } else if (!ax[0].active) {               // 팬 끝 -> 반전
      sweepDir = -sweepDir;
      if (!sUni) {
        line++;
        moveTo(0, sweepDir > 0 ? sPmax : sPmin, sVpan);
      } else if (sweepDir < 0) {              // 측정 끝 -> 빠르게 복귀 (측정 안 함)
        moveTo(0, sPmin, V_FAST);
      } else {                                // 복귀 끝 -> 다음 줄 측정
        line++;
        moveTo(0, sPmax, sVpan);
      }
    }
  } else if (state == ST_FINISH && !ax[0].active && !ax[1].active) {
    state = ST_IDLE;
    Serial.println(F("D"));
  } else if (state == ST_MOVE && !ax[0].active && !ax[1].active) {
    state = ST_IDLE;
  }
  planAxis(0, dt);
  planAxis(1, dt);
  if (!measuring()) badWindow = true;
}

// ---------------------------------------------------------------- 레이저
uint32_t budgetUs = 33000;
int32_t lastPan = 0, lastTilt = 0;
uint32_t lastReadyUs = 0, periodUs = 0;
bool laserOk = false;

bool initLaser() {
  if (!laser.init()) return false;
  // 장거리 모드 (~2 m)
  laser.setSignalRateLimit(0.1);
  laser.setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
  laser.setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
  laser.setMeasurementTimingBudget(budgetUs);
  laser.startContinuous(0);
  lastReadyUs = micros();
  badWindow = true;
  return true;
}

void setBudget(uint32_t us) {
  us = constrain(us, 20000UL, 200000UL);
  if (!laserOk) { budgetUs = us; return; }
  laser.stopContinuous();
  laser.setMeasurementTimingBudget(us);
  budgetUs = us;
  laser.startContinuous(0);
  badWindow = true;
}

void pollLaser() {
  if (!laserOk) return;
  if ((laser.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) return;
  int32_t pNow = readPos(0), tNow = readPos(1);
  uint32_t now = micros();
  uint8_t st = (laser.readReg(VL53L0X::RESULT_RANGE_STATUS) >> 3) & 0x0F;
  uint16_t mm = laser.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
  laser.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
  periodUs = now - lastReadyUs;
  lastReadyUs = now;
  bool valid = !badWindow;
  badWindow = false;
  if (!measuring()) badWindow = true;
  if (valid) {
    Serial.print('S'); Serial.print(',');
    Serial.print(line); Serial.print(',');
    Serial.print(lastPan + pNow); Serial.print(',');
    Serial.print(lastTilt + tNow); Serial.print(',');
    Serial.print(mm); Serial.print(',');
    Serial.println(st);
  } else {
    Serial.print(F("R,")); Serial.print(mm); Serial.print(','); Serial.println(st);
  }
  lastPan = pNow; lastTilt = tNow;
}

// ---------------------------------------------------------------- 명령
char buf[96];
uint8_t blen = 0;

void handle(char *s) {
  char *cmd = strtok(s, " ");
  if (!cmd) return;
  if (!strcmp(cmd, "SCAN")) {
    float a[7];
    for (uint8_t k = 0; k < 7; k++) { char *t = strtok(NULL, " "); if (!t) { Serial.println(F("E,args")); return; } a[k] = atof(t); }
    char *u = strtok(NULL, " ");               // 8번째(선택): 1 = 한 방향 스캔
    startScan(a[0], a[1], a[2], a[3], a[4], a[5], (uint32_t)a[6], u && atoi(u), false);
  } else if (!strcmp(cmd, "SCAN2D")) {         // SCAN2D pmin pmax tilt vpan budget [uni]
    float a[5];
    for (uint8_t k = 0; k < 5; k++) { char *t = strtok(NULL, " "); if (!t) { Serial.println(F("E,args")); return; } a[k] = atof(t); }
    char *u = strtok(NULL, " ");
    startScan(a[0], a[1], a[2], a[2], a[3], 1.0f, (uint32_t)a[4], u && atoi(u), true);
  } else if (!strcmp(cmd, "STOP")) {
    stopAll();
    Serial.println(F("I,stopped"));
  } else if (!strcmp(cmd, "HOME")) {
    state = ST_MOVE; moveTo(0, 0, V_FAST); moveTo(1, 0, V_FAST);
  } else if (!strcmp(cmd, "ZERO")) {
    if (ax[0].active || ax[1].active) { Serial.println(F("E,busy")); return; }
    setPos(0, 0); setPos(1, 0); Serial.println(F("I,zeroed"));
  } else if (!strcmp(cmd, "MOVE")) {
    char *t1 = strtok(NULL, " "), *t2 = strtok(NULL, " ");
    if (!t1 || !t2) return;
    float p = constrain(atof(t1), -PAN_LIMIT_DEG, PAN_LIMIT_DEG);
    float t = constrain(atof(t2), TILT_MIN_DEG, TILT_MAX_DEG);
    state = ST_MOVE; moveTo(0, deg2steps(p), V_FAST); moveTo(1, deg2steps(t), V_FAST);
  } else if (!strcmp(cmd, "INV")) {
    char *t1 = strtok(NULL, " "), *t2 = strtok(NULL, " ");
    if (!t1 || !t2) return;
    invA[0] = atoi(t1) ? 1 : 0; invA[1] = atoi(t2) ? 1 : 0;
  } else if (!strcmp(cmd, "BUDGET")) {
    char *t1 = strtok(NULL, " ");
    if (t1) setBudget((uint32_t)atol(t1));
  } else if (!strcmp(cmd, "PING")) {
    Serial.println(laserOk ? F("I,pong laser=ok") : F("I,pong laser=FAIL"));
  } else {
    Serial.println(F("E,unknown"));
  }
}

void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (blen) { buf[blen] = 0; handle(buf); blen = 0; }
    } else if (blen < sizeof(buf) - 1) {
      buf[blen++] = c;
    }
  }
}

// ---------------------------------------------------------------- setup/loop
void setup() {
  DDRB |= 0x0F;   // D8..D11
  DDRD |= 0xF0;   // D4..D7
  writeCoils(0, 0); writeCoils(1, 0);
  Serial.begin(115200);

  noInterrupts();
  TCCR1A = 0; TCCR1B = 0; TCNT1 = 0;
  OCR1A = (F_CPU / 8 / TICK_HZ) - 1;      // 199
  TCCR1B |= (1 << WGM12) | (1 << CS11);   // CTC, /8
  TIMSK1 |= (1 << OCIE1A);
  interrupts();

  Wire.begin();
  Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);        // 센서 선이 빠지거나 눌려도 멈추지 않는다
#endif
  laser.setTimeout(100);
  laserOk = initLaser();
  if (laserOk) {
    Serial.println(F("I,ready laser=ok"));
  } else {
    Serial.println(F("E,VL53L0X init failed"));
  }
}

void loop() {
  static uint32_t tPlan = micros(), tPos = millis(), tPer = millis();
  pollSerial();
  uint32_t now = micros();
  if (now - tPlan >= PLAN_US) {
    float dt = (now - tPlan) * 1e-6f;
    tPlan = now;
    planner(min(dt, 0.01f));
  }
  pollLaser();
  if (millis() - tPos >= 50) {
    tPos = millis();
    Serial.print(F("P,")); Serial.print(readPos(0)); Serial.print(',');
    Serial.print(readPos(1)); Serial.print(',');
    Serial.print((int)state); Serial.print(','); Serial.println(line);
  }
  if (millis() - tPer >= 1000) {
    tPer = millis();
    Serial.print(F("T,")); Serial.println(periodUs);
    // 센서가 응답을 멈추면 알리고 다시 초기화한다
    if (!laserOk || micros() - lastReadyUs > 1000000UL) {
      Serial.println(F("E,VL53L0X no data - 센서 배선 확인, 재시도"));
      laserOk = initLaser();
    }
  }
}

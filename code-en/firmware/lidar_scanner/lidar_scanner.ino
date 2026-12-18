/*
  Pan-Tilt LiDAR scanner firmware
  ------------------------------------------------------------
  HW : Arduino Uno, 28BYJ-48 x2 + ULN2003 x2, VL53L0X (I2C)
  LIB: "VL53L0X" by Pololu (install from the Arduino Library Manager)

  Wiring
    Pan  ULN2003 IN1..IN4  -> D8, D9, D10, D11   (PORTB 0..3)
    Tilt ULN2003 IN1..IN4 -> D4, D5, D6, D7     (PORTD 4..7)
    VL53L0X SDA->A4, SCL->A5, VIN->5V, GND->GND
    Power the ULN2003 +5V from a separate 5 V supply (2 A or more); share GND with the Uno

  Operation
    - A 10 kHz Timer1 interrupt half-steps both axes at the same time with a DDA
    - A 500 Hz planner generates a trapezoidal accel/decel speed profile
    - Scan: the pan goes back and forth (accel/decel happens in margins outside the scan range),
            the tilt keeps rising at a very slow constant speed -> both motors keep moving
    - Only samples taken while both axes were at constant speed (cruise) are sent as S
    - Each sample's angle = midpoint of the positions at measurement start and finish
    - Margin = accel distance + backlash (3°) + settle (1.5°): on entering the measured range
      the gear backlash is taken up and the wobble has settled, at constant speed
    - One-way scan (uni=1): measure only while the pan moves in the + direction, return fast in the - direction.
      The same gear flank is always engaged while measuring, so backlash and measurement lag
      do not alternate from line to line (removes the zigzag of a back-and-forth scan)

  Serial 115200, one line per message
    PC->Arduino
      SCAN pmin pmax tmin tmax vpan_dps res_deg budget_us [uni]
      STOP | HOME | ZERO | MOVE pan_deg tilt_deg | INV pan tilt | BUDGET us | PING
    Arduino->PC
      P,pan,tilt,state,line           position (steps) 20 Hz
      S,line,pan2,tilt2,mm,status     valid sample (pan2/tilt2 = start + end step sum)
      R,mm,status                     invalid (accel/decel/stopped) sample - for drawing the beam
      T,period_us                     measured measurement period (1 Hz)
      D                               scan done
      I,text / E,text
*/
#include <Wire.h>
#include <VL53L0X.h>

// ---------------------------------------------------------------- constants
const float STEPS_PER_REV = 4075.7728f;          // 28BYJ-48 half-step (63.684:1)
const float SPD = STEPS_PER_REV / 360.0f;        // steps / deg
const float ACC_PAN = 1500.0f;                   // steps/s^2
const float ACC_TILT = 1500.0f;
const float V_FAST = 600.0f;                     // travel speed steps/s
const float V_MAX = 750.0f;                      // absolute maximum
const float PAN_LIMIT_DEG = 150.0f;   // scan range limit
const float PAN_TRAVEL_DEG = 155.0f;  // real travel limit (incl. accel/decel margin): because of the base cable-slot bridge
const float TILT_MIN_DEG = -80.0f;
const float TILT_MAX_DEG = 90.0f;
const float BACKLASH_DEG = 3.0f;    // margin: distance for the gear backlash to be taken up
const float SETTLE_DEG = 1.5f;      // margin: distance for the wobble after acceleration to settle
const uint32_t TICK_HZ = 10000UL;
const uint32_t PLAN_US = 2000UL;                 // 500 Hz
const int32_t STEP_ONE = 16777216L;              // 1 step (fixed point 2^24)

VL53L0X laser;

// ---------------------------------------------------------------- step ISR
volatile int32_t posA[2] = {0, 0};   // 0 pan, 1 tilt
volatile int32_t incA[2] = {0, 0};   // 1/16777216 step per tick (can express even a very slow tilt speed)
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

// ---------------------------------------------------------------- axis planner
bool holdTilt = false;   // keep the tilt coils on during a 2D scan (fixed height)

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
    bool hold = (i == 1 && holdTilt);                                  // 2D: hold the tilt height
    if (enA[i] && !hold && millis() - A.idleSince > 1500) energize(i, false);   // avoid heating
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

// ---------------------------------------------------------------- scan state
enum State : uint8_t { ST_IDLE = 0, ST_PREP = 1, ST_RUN = 2, ST_FINISH = 3, ST_MOVE = 4 };
State state = ST_IDLE;
int32_t sPmin, sPmax, sTmin, sTmax, sMargin;
float sVpan, sVtilt;
int16_t line = 0;
int8_t sweepDir = 1;
bool sUni = false;
bool s2D = false;      // 2D mode: tilt fixed, keep sweeping left-right until STOP
bool badWindow = true;

int32_t deg2steps(float d) { return (int32_t)lround(d * SPD); }

// time for stop -> move d[steps] -> stop (trapezoidal/triangular speed)
float passTime(float d, float v, float a) {
  if (d >= v * v / a) return d / v + v / a;
  return 2.0f * sqrt(d / a);
}

// may this measurement be used as a point: scanning, pan at constant speed, tilt at constant speed (tilt stopped in 2D), and (if one-way) in the measuring direction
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
  // clip the pan margin at the travel limit (that part is not constant speed, so it is not measured anyway)
  int32_t lim = deg2steps(PAN_TRAVEL_DEG);
  if (sPmin < -lim) sPmin = -lim;
  if (sPmax > lim) sPmax = lim;
  sTmin = deg2steps(tmin);
  sTmax = deg2steps(tmax);
  // so that the tilt rises by res during one measured line (one-way: measure + return)
  float d = (float)(sPmax - sPmin);
  float tSweep = passTime(d, sVpan, ACC_PAN);
  if (uni) tSweep += passTime(d, V_FAST, ACC_PAN);
  tSweep += 2.0f * PLAN_US * 1e-6f;          // planner cycles needed to start the next move at the end
  sVtilt = twoD ? 120.0f : (res * SPD) / tSweep;   // 2D: rise slowly just by the backlash, then hold
  setBudget(budget);
  moveTo(0, sPmin, V_FAST);
  // the tilt also starts from below and rises: it enters the measured range after the backlash is taken up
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
    if (!s2D && !ax[1].active) {              // tilt end reached -> finish (2D continues until STOP)
      state = ST_FINISH;
      moveTo(0, 0, V_FAST);
      moveTo(1, 0, V_FAST);
    } else if (!ax[0].active) {               // pan end -> reverse
      sweepDir = -sweepDir;
      if (!sUni) {
        line++;
        moveTo(0, sweepDir > 0 ? sPmax : sPmin, sVpan);
      } else if (sweepDir < 0) {              // measuring done -> fast return (no measuring)
        moveTo(0, sPmin, V_FAST);
      } else {                                // return done -> measure the next line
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

// ---------------------------------------------------------------- laser
uint32_t budgetUs = 33000;
int32_t lastPan = 0, lastTilt = 0;
uint32_t lastReadyUs = 0, periodUs = 0;
bool laserOk = false;

bool initLaser() {
  if (!laser.init()) return false;
  // long-range mode (~2 m)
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

// ---------------------------------------------------------------- commands
char buf[96];
uint8_t blen = 0;

void handle(char *s) {
  char *cmd = strtok(s, " ");
  if (!cmd) return;
  if (!strcmp(cmd, "SCAN")) {
    float a[7];
    for (uint8_t k = 0; k < 7; k++) { char *t = strtok(NULL, " "); if (!t) { Serial.println(F("E,args")); return; } a[k] = atof(t); }
    char *u = strtok(NULL, " ");               // 8th (optional): 1 = one-way scan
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
  Wire.setWireTimeout(3000, true);        // do not hang even if the sensor wire comes loose or is pinched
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
    // if the sensor stops answering, report it and re-initialise
    if (!laserOk || micros() - lastReadyUs > 1000000UL) {
      Serial.println(F("E,VL53L0X no data - check the sensor wiring, retrying"));
      laserOk = initLaser();
    }
  }
}

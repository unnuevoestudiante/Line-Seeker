#include <Arduino.h>
#include <esp_task_wdt.h>

/*
  SEGUIDOR DE LINEA - v4 (VERSION QUE FUNCIONA)
  - Formula de velocidad LINEAL
  - K_CORR = 55
  - DEN fijo en 0.05
  - HOLD con pivote en sitio
  - Auto-tuning con comandos serial
*/

const int N = 6;
const int pins[N] = {36, 39, 34, 35, 32, 33};
const int ENA = 5, IN1 = 18, IN2 = 19;
const int IN3 = 21, IN4 = 22, ENB = 23;
const int LED = 2;

const int PWM_FREQ = 5000;
const int PWM_RES  = 8;

// ---------- UMBRALES ----------
const int BLANCO = 2300;
const int NEGRO  = 3050;
const float W[N] = {-5, -3, -1, 1, 3, 5};

// ---------- VELOCIDADES (auto-tuning suave) ----------
int VMAX_BASE = 220;
int VMIN_BASE = 130;
int VMAX_MAX  = 255;
int VMIN_MAX  = 145;

int VMAX = VMAX_BASE;
int VMIN = VMIN_BASE;

const unsigned long RAMP_OK_MS = 3500;
const int RAMP_STEP_VMAX = 5;
const int RAMP_STEP_VMIN = 2;
const int PENALTY_VMAX   = 20;
const int PENALTY_VMIN   = 8;

unsigned long lastOK = 0;

// ---------- CORRECCION ----------
float K_CORR   = 70.0f;
int   CORR_MAX = 255;

// ---------- ZONA MUERTA ----------
const int DEADZONE = 70;

// ---------- LOOKAHEAD ----------
const float K_LOOK   = 0.20f;
const float LOOK_MAX = 4.5f;

// ---------- PRE-FRENADO ----------
const float PRE_BRAKE    = 0.55f;
const float PRE_LOOK_MIN = 0.7f;
const float PRE_LOOK_MAX = 3.5f;

// ---------- RECUPERACION ----------
const unsigned long COAST_MS     = 30;
const unsigned long HOLD_MS      = 350;
const unsigned long LOOKAHEAD_MS = 200;
int VEL_REVERSA_FWD = 120;

const bool  HOLD_ES_PIVOTE   = true;
const int   HOLD_PIVOT_PWM   = 200;
const int   HOLD_FWD_PWM     = 110;
const int   HOLD_TURN_PWM    = 120;

// ---------- PICO DE V ----------
const float UMBRAL_PICO_CORR = 40.0f;
const int   PICO_SPIN_PWM    = 140;
const float PICO_MARGEN      = 1.02f;

// ---------- PIVOTE ----------
const bool  USAR_PIVOTE = true;
const int   SHARP_CORR  = 70;
const int   PIVOT_PWM   = 130;
const unsigned long PIVOT_MS = 700;

// ---------- RECUPERACION EN RECTO ----------
const float STRAIGHT_CORR = 25.0f;
const unsigned long BACKUP_MS = 450;
const int   BACKUP_PWM        = 160;
const unsigned long EMERG_SWAP_MS = 600;
const int   EMERG_SPIN_PWM        = 140;

// ---------- ANTI-CONGELAMIENTO ----------
const unsigned long STUCK_MS      = 2000;
const int           STUCK_PWM_MIN = 50;

// ---------- LOG ----------
const unsigned long SENS_LOG_MS = 200;
unsigned long lastSensLog = 0;

// ---------- ESTADO ----------
int lastL = 0, lastR = 0, lastCorr = 0;
unsigned long lostStart = 0;
unsigned long lastLoopUs = 0, lastLog = 0;
float posPrev = 0, dposFilt = 0;
int  searchDir = 0;
bool sharpLoss    = false;
bool straightLoss = false;
unsigned long stuckStart = 0;

int aplicarDeadzone(int v) {
  if (v == 0) return 0;
  if (v > 0 && v < DEADZONE)  return DEADZONE;
  if (v < 0 && v > -DEADZONE) return -DEADZONE;
  return v;
}

int leerSensor(int pin) {
  long s = 0;
  for (int k = 0; k < 4; k++) s += analogRead(pin);
  return s / 4;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(LED, OUTPUT); digitalWrite(LED, HIGH);
  for (int i = 0; i < N; i++) {
    pinMode(pins[i], INPUT);
    analogSetPinAttenuation(pins[i], ADC_11db);
  }
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  ledcAttach(ENA, PWM_FREQ, PWM_RES);
  ledcAttach(ENB, PWM_FREQ, PWM_RES);
  brake();

  Serial.println();
  Serial.println("=== SEGUIDOR v4 ===");
  Serial.println("Comandos: '+' sube, '-' baja, 'r' reset");
  Serial.println("SENSORES: S0    S1    S2    S3    S4    S5   |  den   pos");
  Serial.println("-----------------------------------------------------------");
  delay(3000);
  esp_task_wdt_add(NULL);
  lastOK = millis();
  lastLoopUs = micros();
}

void loop() {
  esp_task_wdt_reset();

  // ================= COMANDOS SERIAL =================
  if (Serial.available()) {
    char c = Serial.read();
    if (c == '+') {
      VMAX = min(VMAX + 10, VMAX_MAX);
      VMIN = min(VMIN + 5, VMIN_MAX);
      Serial.print("UP  VMAX="); Serial.print(VMAX);
      Serial.print(" VMIN="); Serial.println(VMIN);
    } else if (c == '-') {
      VMAX = max(VMAX - 10, VMAX_BASE);
      VMIN = max(VMIN - 5, VMIN_BASE);
      Serial.print("DN  VMAX="); Serial.print(VMAX);
      Serial.print(" VMIN="); Serial.println(VMIN);
    } else if (c == 'r') {
      VMAX = VMAX_BASE; VMIN = VMIN_BASE;
      Serial.println("RESET velocidad");
    }
  }

  unsigned long now = micros();
  if (now - lastLoopUs < 1000) return;
  float dt = (now - lastLoopUs) / 1e6f;
  if (dt <= 0) dt = 0.001f;
  lastLoopUs = now;

  // ================= LECTURA =================
  int raw[N];
  float num = 0, den = 0;
  for (int i = 0; i < N; i++) {
    raw[i] = leerSensor(pins[i]);
    float t = (float)(raw[i] - BLANCO) / (float)(NEGRO - BLANCO);
    t = constrain(t, 0.0f, 1.0f);
    t = t * t;
    num += t * W[i];
    den += t;
  }

  // ================= LOG SENSORES =================
  if (millis() - lastSensLog >= SENS_LOG_MS) {
    lastSensLog = millis();
    Serial.print("SENS:");
    for (int i = 0; i < N; i++) {
      Serial.print(" ");
      if (raw[i] < 1000) Serial.print(' ');
      if (raw[i] < 100)  Serial.print(' ');
      if (raw[i] < 10)   Serial.print(' ');
      Serial.print(raw[i]);
    }
    Serial.print(" | den="); Serial.print(den, 2);
    if (den > 0.05f) {
      Serial.print(" pos="); Serial.print(num / den, 2);
    } else {
      Serial.print(" pos=---");
    }
    Serial.println();
  }

  // ================= PICO EN V =================
  int negros = 0;
  float pesoIntIzq = 0, pesoIntDer = 0;
  for (int i = 0; i < N; i++) {
    float t = (float)(raw[i] - BLANCO) / (float)(NEGRO - BLANCO);
    t = constrain(t, 0.0f, 1.0f);
    if (t > 0.5f) negros++;
    if (W[i] < 0) pesoIntIzq += t * (-W[i]);
    if (W[i] > 0) pesoIntDer += t * ( W[i]);
  }
  if (negros >= 5 && fabs((float)lastCorr) < UMBRAL_PICO_CORR) {
    int dir = 0;
    if (pesoIntDer > pesoIntIzq * PICO_MARGEN) dir =  1;
    if (pesoIntIzq > pesoIntDer * PICO_MARGEN) dir = -1;
    if (dir == 0 && fabs((float)lastCorr) > 10)
      dir = (lastCorr > 0) ? 1 : -1;
    if (dir != 0) {
      int L = (dir > 0) ?  PICO_SPIN_PWM : -PICO_SPIN_PWM;
      int R = (dir > 0) ? -PICO_SPIN_PWM :  PICO_SPIN_PWM;
      setMotors(L, R);
      lastL = L; lastR = R;
      lastCorr = (dir > 0) ? PICO_SPIN_PWM : -PICO_SPIN_PWM;
      return;
    }
  }

  // ================= SIN LINEA =================
  if (den < 0.05f) {
    stuckStart = 0;
    if (lostStart == 0) {
      lostStart = millis();
      searchDir    = (lastCorr >= 0) ? 1 : -1;
      sharpLoss    = USAR_PIVOTE && (abs(lastCorr) >= SHARP_CORR);
      straightLoss = (fabs((float)lastCorr) < STRAIGHT_CORR);
      VMAX = max(VMAX - PENALTY_VMAX, VMAX_BASE);
      VMIN = max(VMIN - PENALTY_VMIN, VMIN_BASE);
      Serial.print("PERDIDA lc="); Serial.print(lastCorr);
      Serial.print(" dir="); Serial.print(searchDir);
      Serial.print(" sh="); Serial.print(sharpLoss);
      Serial.print(" rec="); Serial.print(straightLoss);
      Serial.print(" V="); Serial.println(VMAX);
    }
    unsigned long t = millis() - lostStart;

    if (t < COAST_MS) {
      setMotors(lastL, lastR);
    }
    else if (straightLoss && t < COAST_MS + BACKUP_MS) {
      setMotors(-BACKUP_PWM, -BACKUP_PWM);
    }
    else if (sharpLoss && t < COAST_MS + PIVOT_MS) {
      int dir = searchDir;
      setMotors((dir > 0) ? PIVOT_PWM : -PIVOT_PWM,
                (dir > 0) ? -PIVOT_PWM : PIVOT_PWM);
    }
    else if (straightLoss && t < COAST_MS + BACKUP_MS + PIVOT_MS) {
      int dir = searchDir;
      setMotors((dir > 0) ? PIVOT_PWM : -PIVOT_PWM,
                (dir > 0) ? -PIVOT_PWM : PIVOT_PWM);
    }
    else if (!straightLoss && !sharpLoss && t < COAST_MS + HOLD_MS) {
      int dir = searchDir;
      if (HOLD_ES_PIVOTE) {
        int L = (dir > 0) ?  HOLD_PIVOT_PWM : -HOLD_PIVOT_PWM;
        int R = (dir > 0) ? -HOLD_PIVOT_PWM :  HOLD_PIVOT_PWM;
        setMotors(L, R);
      } else {
        int L = HOLD_FWD_PWM + ((dir > 0) ?  HOLD_TURN_PWM : -HOLD_TURN_PWM);
        int R = HOLD_FWD_PWM + ((dir > 0) ? -HOLD_TURN_PWM :  HOLD_TURN_PWM);
        L = constrain(L, -255, 255);
        R = constrain(R, -255, 255);
        setMotors(aplicarDeadzone(L), aplicarDeadzone(R));
      }
    }
    else if (!straightLoss && !sharpLoss &&
             t < COAST_MS + HOLD_MS + LOOKAHEAD_MS) {
      setMotors(VEL_REVERSA_FWD, VEL_REVERSA_FWD);
    }
    else {
      int dir = ((t / EMERG_SWAP_MS) % 2 == 0) ? searchDir : -searchDir;
      setMotors((dir > 0) ? EMERG_SPIN_PWM : -EMERG_SPIN_PWM,
                (dir > 0) ? -EMERG_SPIN_PWM : EMERG_SPIN_PWM);
    }
    digitalWrite(LED, (millis() / 200) % 2);
    return;
  }

  bool recien = (lostStart != 0);
  lostStart = 0;

  // ================= SEGUIMIENTO NORMAL =================
  float pos = num / den;
  pos = constrain(pos, -3.5f, 3.5f);

  if (recien) {
    posPrev = pos;
    dposFilt = 0;
    lastOK = millis();
  }

  float dpos = (pos - posPrev) / dt;
  posPrev = pos;
  dposFilt = 0.6f * dposFilt + 0.4f * dpos;

  float look = constrain(dposFilt * K_LOOK, -LOOK_MAX, LOOK_MAX);
  float posEff = pos + look;

  float ap = fabs(posEff);
  float base = VMAX - (VMAX - VMIN) * constrain(ap / 3.5f, 0.0f, 1.0f);

  float lookAbs = fabs(look);
  float anticip = 0.0f;
  bool entrando = (look * pos >= 0.0f) && (lookAbs > PRE_LOOK_MIN);
  if (entrando) {
    anticip = constrain((lookAbs - PRE_LOOK_MIN) / (PRE_LOOK_MAX - PRE_LOOK_MIN),
                        0.0f, 1.0f);
  }
  base *= (1.0f - PRE_BRAKE * anticip);

  float corr = K_CORR * posEff;
  corr = constrain(corr, -(float)CORR_MAX, (float)CORR_MAX);

  int L = (int)(base + corr);
  int R = (int)(base - corr);
  L = constrain(L, -255, 255);
  R = constrain(R, -255, 255);
  L = aplicarDeadzone(L);
  R = aplicarDeadzone(R);

  bool motoresQuietos = (abs(L) < STUCK_PWM_MIN && abs(R) < STUCK_PWM_MIN);
  if (motoresQuietos) {
    if (stuckStart == 0) stuckStart = millis();
    else if (millis() - stuckStart > STUCK_MS) {
      Serial.println("!!! DESBLOQUEO");
      L = 180; R = 180;
      stuckStart = 0;
    }
  } else {
    stuckStart = 0;
  }

  setMotors(L, R);

  if (millis() - lastOK > RAMP_OK_MS) {
    lastOK = millis();
    if (VMAX < VMAX_MAX) VMAX = min(VMAX + RAMP_STEP_VMAX, VMAX_MAX);
    if (VMIN < VMIN_MAX) VMIN = min(VMIN + RAMP_STEP_VMIN, VMIN_MAX);
  }

  lastL = L;
  lastR = R;
  lastCorr = (int)corr;
  digitalWrite(LED, HIGH);

  if (millis() - lastLog >= 100) {
    lastLog = millis();
    Serial.print("pos=");  Serial.print(pos, 2);
    Serial.print(" look="); Serial.print(look, 2);
    Serial.print(" V=");   Serial.print(VMAX);
    Serial.print("/");     Serial.print(VMIN);
    Serial.print(" base="); Serial.print(base, 0);
    Serial.print(" corr="); Serial.print(corr, 0);
    Serial.print(" L=");   Serial.print(L);
    Serial.print(" R=");   Serial.println(R);
  }
}

void setMotors(int l, int r) {
  if (l > 0)      { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);  ledcWrite(ENA, l); }
  else if (l < 0) { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); ledcWrite(ENA, -l); }
  else            { digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW);  ledcWrite(ENA, 0); }

  if (r > 0)      { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);  ledcWrite(ENB, r); }
  else if (r < 0) { digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); ledcWrite(ENB, -r); }
  else            { digitalWrite(IN3, LOW);  digitalWrite(IN4, LOW);  ledcWrite(ENB, 0); }
}

void brake() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW); ledcWrite(ENA, 0);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW); ledcWrite(ENB, 0);
}

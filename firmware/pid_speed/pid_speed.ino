/*
 * pid_speed.ino  -  PID speed control of the JGA25-370 motor (Arduino Uno + L298N)
 *
 * Same control law, filter, sampling period and clamping as the thesis sketch
 * (Lampiran B), so the old results stay comparable.  Additions:
 *   - prints a header with the gain ID and gains, so every log carries its
 *     own provenance (fix for problem 3);
 *   - logs the applied PWM and the raw (unfiltered) speed as well;
 *   - optional full-quadrature counting (EDGES = 4) to reduce the speed
 *     quantisation from ~24.8 RPM/count to ~6.2 RPM/count (set EDGES 1 to
 *     reproduce the thesis exactly);
 *   - a LOAD_MARK command ('m' on the serial line) writes a marker into the
 *     log when you add/remove a load during the in-operation load-change test;
 *   - English messages.
 *
 * Serial protocol (115200 baud, newline-terminated), used by tools/log_serial.py:
 *   host -> "G <id> <Kp> <Ki> <Kd> <setpoint_rpm> <duration_ms>\n"
 *   board -> "#ID <id>", "#GAINS Kp Ki Kd", "#SP ...", "#EDGES ...", "#BEGIN"
 *            then one line per sample: t_ms setpoint rpm_filt rpm_raw pwm mark
 *            and finally "#END"
 *   host -> "m"  during a run -> next sample has mark = 1
 */

// ==================== PINS ====================
#define ENCA 3          // channel A (only used when EDGES == 4)
#define ENCB 2          // channel B (thesis: RISING interrupt on this pin)
#define PWM_PIN 10      // L298N ENA
// IN1/IN2 of the L298N are hard-wired for one direction in the thesis set-up.

// ==================== SETTINGS (keep equal to config/plant_config.yaml) ====
#define EDGES 1                     // 1 = thesis (RISING on B); 4 = quadrature x4
#define PPR 11.0f
#define GEAR_RATIO 4.4f
#define FILTER_ALPHA 0.2f
#define DT 0.05f                    // 50 ms
#define PWM_MAX 255
#define INTEGRAL_MAX 1000.0f

const float COUNTS_PER_OUT_REV = PPR * EDGES * GEAR_RATIO;
const float RPM_PER_COUNT_PER_S = 60.0f / COUNTS_PER_OUT_REV;

volatile long encoderCount = 0;
long lastCount = 0;
float filteredSpeed = 0, integral = 0, lastError = 0;
float Kp = 0, Ki = 0, Kd = 0, setpoint = 500.0f;
unsigned long durationMs = 5000, lastMicros = 0, startMillis = 0;
bool running = false;
volatile bool markNext = false;
String line = "";
String gainId = "NA";

#if EDGES == 4
volatile uint8_t lastAB = 0;
const int8_t QDEC[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
void isrQuad() {
  uint8_t ab = (digitalRead(ENCA) << 1) | digitalRead(ENCB);
  // count magnitude only: the motor runs in one direction
  int8_t d = QDEC[(lastAB << 2) | ab];
  if (d != 0) encoderCount++;
  lastAB = ab;
}
#else
void isrB() { encoderCount++; }
#endif

void setup() {
  Serial.begin(115200);
  pinMode(PWM_PIN, OUTPUT);
  analogWrite(PWM_PIN, 0);
#if EDGES == 4
  pinMode(ENCA, INPUT_PULLUP); pinMode(ENCB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCA), isrQuad, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCB), isrQuad, CHANGE);
#else
  pinMode(ENCB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCB), isrB, RISING);
#endif
  line.reserve(80);
  Serial.println(F("#READY send: G <id> <Kp> <Ki> <Kd> <setpoint_rpm> <duration_ms>"));
}

void startRun() {
  Serial.print(F("#ID ")); Serial.println(gainId);
  Serial.print(F("#GAINS ")); Serial.print(Kp, 4); Serial.print(' ');
  Serial.print(Ki, 4); Serial.print(' '); Serial.println(Kd, 4);
  Serial.print(F("#SP ")); Serial.println(setpoint, 1);
  Serial.print(F("#EDGES ")); Serial.println(EDGES);
  Serial.println(F("#COLUMNS t_ms setpoint rpm_filt rpm_raw pwm mark"));
  Serial.println(F("#BEGIN"));
  noInterrupts(); encoderCount = 0; interrupts();
  lastCount = 0; filteredSpeed = 0; integral = 0; lastError = 0;
  startMillis = millis(); lastMicros = micros();
  running = true;
}

void parseLine(String s) {
  s.trim();
  if (s.length() == 0) return;
  if (s == "m") { markNext = true; return; }
  if (s.charAt(0) != 'G') { Serial.println(F("#ERR unknown command")); return; }
  char buf[96]; s.toCharArray(buf, sizeof(buf));
  char *tok = strtok(buf, " ");          // "G"
  tok = strtok(NULL, " "); if (!tok) return; gainId = String(tok);
  tok = strtok(NULL, " "); if (!tok) return; Kp = atof(tok);
  tok = strtok(NULL, " "); if (!tok) return; Ki = atof(tok);
  tok = strtok(NULL, " "); if (!tok) return; Kd = atof(tok);
  tok = strtok(NULL, " "); if (tok) setpoint = atof(tok);
  tok = strtok(NULL, " "); if (tok) durationMs = atol(tok);
  startRun();
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') { parseLine(line); line = ""; }
    else if (c != '\r') line += c;
  }
  if (!running) return;

  unsigned long now = micros();
  float dt = (now - lastMicros) / 1000000.0f;
  if (dt < DT) return;

  unsigned long elapsed = millis() - startMillis;
  noInterrupts(); long c = encoderCount; interrupts();
  long dc = c - lastCount;
  float raw = (dc * RPM_PER_COUNT_PER_S) / dt;
  filteredSpeed = FILTER_ALPHA * raw + (1.0f - FILTER_ALPHA) * filteredSpeed;

  float error = setpoint - filteredSpeed;
  integral += error * dt;
  if (integral > INTEGRAL_MAX) integral = INTEGRAL_MAX;
  else if (integral < -INTEGRAL_MAX) integral = -INTEGRAL_MAX;
  float derivative = (error - lastError) / dt;
  float u = Kp * error + Ki * integral + Kd * derivative;
  int pwm = constrain((int)u, 0, PWM_MAX);
  analogWrite(PWM_PIN, pwm);

  lastCount = c; lastError = error; lastMicros = now;

  Serial.print(elapsed); Serial.print(' ');
  Serial.print(setpoint, 1); Serial.print(' ');
  Serial.print(filteredSpeed, 2); Serial.print(' ');
  Serial.print(raw, 2); Serial.print(' ');
  Serial.print(pwm); Serial.print(' ');
  Serial.println(markNext ? 1 : 0);
  markNext = false;

  if (elapsed >= durationMs) {
    running = false;
    analogWrite(PWM_PIN, 0);
    Serial.println(F("#END"));
  }
}

/*
 * motor_ident.ino  -  Open-loop identification experiment (fix for problems 1 and 2)
 *
 * Applies a PWM staircase to the motor and logs the speed with EXACTLY the
 * same measurement chain as pid_speed.ino (same encoder edges, same 50 ms
 * period, same IIR filter).  The resulting log is fitted by identify.py to a
 * PWM -> RPM model in the units the controller really uses.
 *
 * Run it once per load condition (no load, 100 g wheel, 300 g wheel).
 *
 * Serial protocol (115200 baud):
 *   host -> "I <tag>\n"   starts the staircase, tag is copied into the header
 *   board -> "#TAG <tag>", "#EDGES n", "#COLUMNS t_ms pwm rpm_filt rpm_raw", "#BEGIN",
 *            samples..., "#END"
 */
#define ENCA 3
#define ENCB 2
#define PWM_PIN 10
#define EDGES 1                  // keep equal to pid_speed.ino
#define PPR 11.0f
#define GEAR_RATIO 4.4f
#define FILTER_ALPHA 0.2f
#define DT 0.05f

// staircase: {pwm, hold time in ms}.  Covers low, medium and high duty cycles,
// and a step DOWN so that the fit sees both acceleration and deceleration.
const int STEPS = 8;
const int PWM_LEVEL[STEPS] = {0,   60,  100, 140, 200, 255, 120, 0};
const unsigned int HOLD_MS[STEPS] = {500, 1500, 1500, 1500, 1500, 1500, 1500, 1000};

const float COUNTS_PER_OUT_REV = PPR * EDGES * GEAR_RATIO;
volatile long encoderCount = 0;

#if EDGES == 4
volatile uint8_t lastAB = 0;
const int8_t QDEC[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
void isrQuad() {
  uint8_t ab = (digitalRead(ENCA) << 1) | digitalRead(ENCB);
  if (QDEC[(lastAB << 2) | ab] != 0) encoderCount++;
  lastAB = ab;
}
#else
void isrB() { encoderCount++; }
#endif

String line = "";

void setup() {
  Serial.begin(115200);
  pinMode(PWM_PIN, OUTPUT); analogWrite(PWM_PIN, 0);
#if EDGES == 4
  pinMode(ENCA, INPUT_PULLUP); pinMode(ENCB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCA), isrQuad, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCB), isrQuad, CHANGE);
#else
  pinMode(ENCB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCB), isrB, RISING);
#endif
  Serial.println(F("#READY send: I <tag>"));
}

void runStaircase(String tag) {
  Serial.print(F("#TAG ")); Serial.println(tag);
  Serial.print(F("#EDGES ")); Serial.println(EDGES);
  Serial.println(F("#COLUMNS t_ms pwm rpm_filt rpm_raw"));
  Serial.println(F("#BEGIN"));
  noInterrupts(); encoderCount = 0; interrupts();
  long lastCount = 0; float filt = 0;
  unsigned long t0 = millis(), lastMicros = micros();
  int idx = 0; unsigned long stepStart = 0; int pwm = PWM_LEVEL[0];
  analogWrite(PWM_PIN, pwm);
  while (idx < STEPS) {
    unsigned long now = micros();
    float dt = (now - lastMicros) / 1000000.0f;
    if (dt < DT) continue;
    unsigned long el = millis() - t0;
    noInterrupts(); long c = encoderCount; interrupts();
    float raw = ((c - lastCount) * 60.0f / COUNTS_PER_OUT_REV) / dt;
    filt = FILTER_ALPHA * raw + (1.0f - FILTER_ALPHA) * filt;
    lastCount = c; lastMicros = now;
    Serial.print(el); Serial.print(' '); Serial.print(pwm); Serial.print(' ');
    Serial.print(filt, 2); Serial.print(' '); Serial.println(raw, 2);
    if (el - stepStart >= HOLD_MS[idx]) {
      idx++; stepStart = el;
      if (idx < STEPS) { pwm = PWM_LEVEL[idx]; analogWrite(PWM_PIN, pwm); }
    }
  }
  analogWrite(PWM_PIN, 0);
  Serial.println(F("#END"));
}

void loop() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n') {
      line.trim();
      if (line.startsWith("I")) runStaircase(line.length() > 2 ? line.substring(2) : String("untagged"));
      line = "";
    } else if (ch != '\r') line += ch;
  }
}

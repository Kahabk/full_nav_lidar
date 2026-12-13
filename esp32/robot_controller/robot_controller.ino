#include <Arduino.h>

// ===== MOTOR PINS =====
const int ENA = 5,  IN1 = 18, IN2 = 19;   // left motor
const int ENB = 21, IN3 = 22, IN4 = 23;   // right motor
const int LED_PIN = 2;

// ===== PWM (20 kHz = silent) =====
const int pwmFreq = 20000;
const int pwmResolution = 8;

// ===== YOUR HAND-TUNED VALUES =====
const int LEFT_FWD_PWM   = 191;
const int RIGHT_FWD_PWM  = 255;
const int LEFT_TURN_PWM  = 198;
const int RIGHT_TURN_PWM = 198;

// ===== FAIL-SAFE =====
unsigned long lastCmd = 0;
const unsigned long TIMEOUT_MS = 500;
bool running = false;

char buf[48];
int bufLen = 0;

void stopMotors() {
  ledcWrite(ENA, 0);
  ledcWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  running = false;
}

// Wheel command is a fraction -1..+1 of that wheel's hand-tuned max PWM.
// Equal fractions on both wheels = equal ground speed (the L/R max values
// below already compensate for the motors being different).
const int LEFT_MIN_PWM  = 80;    // below this the motor stalls (tune)
const int RIGHT_MIN_PWM = 100;   // (tune)

int toPwm(float v, int maxPwm, int minPwm) {
  float a = fabsf(v);
  if (a < 0.05f) return 0;
  if (a > 1.0f) a = 1.0f;
  int pwm = (int)(a * maxPwm + 0.5f);
  return pwm < minPwm ? minPwm : pwm;
}

void drive(float l, float r) {
  // opposite directions = in-place spin -> use the spin PWM as the max
  bool turning = (l > 0.05f && r < -0.05f) || (l < -0.05f && r > 0.05f);
  int lMax = turning ? LEFT_TURN_PWM  : LEFT_FWD_PWM;
  int rMax = turning ? RIGHT_TURN_PWM : RIGHT_FWD_PWM;
  int lPwm = toPwm(l, lMax, LEFT_MIN_PWM);
  int rPwm = toPwm(r, rMax, RIGHT_MIN_PWM);

  digitalWrite(IN1, (lPwm > 0 && l > 0) ? HIGH : LOW);
  digitalWrite(IN2, (lPwm > 0 && l < 0) ? HIGH : LOW);
  digitalWrite(IN3, (rPwm > 0 && r > 0) ? HIGH : LOW);
  digitalWrite(IN4, (rPwm > 0 && r < 0) ? HIGH : LOW);
  ledcWrite(ENA, lPwm);
  ledcWrite(ENB, rPwm);
  running = (lPwm > 0 || rPwm > 0);
}

// USB serial:  M <left> <right>   |   S
void handleLine(const char* line) {
  digitalWrite(LED_PIN, !digitalRead(LED_PIN));   // blink on every command
  float l, r;
  if (sscanf(line, "M %f %f", &l, &r) == 2) {
    lastCmd = millis();
    drive(l, r);
  } else if (line[0] == 'S') {
    stopMotors();
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  ledcAttach(ENA, pwmFreq, pwmResolution);
  ledcAttach(ENB, pwmFreq, pwmResolution);
  stopMotors();
  Serial.println("READY");
  for (int i = 0; i < 3; i++) { digitalWrite(LED_PIN, HIGH); delay(200); digitalWrite(LED_PIN, LOW); delay(200); }
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (bufLen > 0) { buf[bufLen] = 0; handleLine(buf); bufLen = 0; }
    } else if (bufLen < (int)sizeof(buf) - 1) {
      buf[bufLen++] = c;
    }
  }
  if (running && millis() - lastCmd > TIMEOUT_MS) stopMotors();   // watchdog
}

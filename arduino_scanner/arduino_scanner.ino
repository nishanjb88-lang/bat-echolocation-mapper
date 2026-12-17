/*
 * ============================================================================
 *  BAT ECHOLOCATION SPATIAL MAPPER - ARDUINO FIRMWARE (v2.0)
 * ============================================================================
 *  Hardware Support:
 *    - Microcontroller : Arduino Uno / Nano / Mega (or compatible)
 *    - Distance Sensor : HC-SR04 Ultrasonic Sensor (or JSN-SR04T waterproof)
 *    - Pan Actuator    : SG90 / MG90S / MG996R Servo (Horizontal 15° - 165°)
 *    - Tilt Actuator   : Optional 2nd Servo for True 3D Pan-Tilt Scanning
 *    - Alert Buzzer    : Optional Passive Piezo Buzzer for proximity chirps
 *
 *  Default Pinout (Matches User Hardware Wiring):
 *    - SG90 PAN SERVO  -> Pin 9  (Orange=D9, Red=5V, Brown=GND)
 *    - HC-SR04 TRIG    -> Pin 10 (VCC=5V, GND=GND)
 *    - HC-SR04 ECHO    -> Pin 11
 *    - TILT SERVO      -> Pin 5  (optional - enable via 3D mode)
 *    - PIEZO BUZZER    -> Pin 8  (optional)
 *    - STATUS LED      -> Pin 13 (built-in LED)
 *
 *  Serial Output Protocol (115200 baud):
 *    - 2D Mode (default):  pan_angle,distance_cm
 *      Example:            90,45.32
 *    - 3D Mode (pan+tilt): pan_angle,tilt_angle,distance_cm
 *      Example:            90,12,45.32
 *    - Out of range sends: -1.00 as distance_cm
 *
 *  Two-Way Serial Commands (from Python UI -> Arduino):
 *    - PAUSE           : Pause sweeping
 *    - RESUME          : Resume sweeping
 *    - CENTER          : Move servos to center (90°, 0°)
 *    - RANGE:<cm>      : Set max range in cm (e.g., RANGE:200)
 *    - STEP:<deg>      : Set pan step size in degrees (e.g., STEP:2)
 *    - MODE:FAST       : Single-sample fast sweep (15ms settle)
 *    - MODE:PRECISION  : Median-of-3 noise-filtered sweep (25ms settle)
 *    - TILT:ON         : Enable 2-axis 3D pan-tilt scanning
 *    - TILT:OFF        : Disable tilt servo (2D horizontal sweep)
 *    - BUZZER:ON / OFF : Toggle onboard piezo proximity chirp
 * ============================================================================
 */

#include <Servo.h>

// ---------------- PIN DEFINITIONS ----------------
const uint8_t PAN_SERVO_PIN  = 9;   // SG90 Orange -> D9 (Red -> 5V, Brown -> GND)
const uint8_t TRIG_PIN       = 10;  // HC-SR04 TRIG -> D10 (VCC -> 5V, GND -> GND)
const uint8_t ECHO_PIN       = 11;  // HC-SR04 ECHO -> D11
const uint8_t TILT_SERVO_PIN = 5;   // Optional 2nd servo for 3D scanning
const uint8_t BUZZER_PIN     = 8;   // Optional passive buzzer
const uint8_t LED_PIN        = LED_BUILTIN;

// ---------------- SCAN CONFIGURATION ----------------
const int   MIN_PAN_ANGLE    = 15;
const int   MAX_PAN_ANGLE    = 165;
const int   TILT_CENTER_DEG  = 90;  // Mechanical center of tilt servo (deg)
const int   MIN_TILT_OFFSET  = -15; // Relative tilt down (deg)
const int   MAX_TILT_OFFSET  = 30;  // Relative tilt up (deg)
const int   TILT_STEP_DEG    = 5;

// Speed of sound at ~22°C: ~344.4 m/s -> 0.03444 cm/us (round-trip / 2 = 0.01722)
const float SOUND_HALF_CM_PER_US = 0.01722f;
const float PROXIMITY_ALERT_CM   = 25.0f;

// ---------------- RUNTIME STATE ----------------
Servo panServo;
Servo tiltServo;

int   panStepDeg      = 2;
float maxRangeCm      = 150.0f;
bool  isPaused        = false;
bool  precisionMode   = true;   // Median-of-3 filtering by default
bool  tiltEnabled     = false;  // Set true or send TILT:ON for 3D pan-tilt
bool  buzzerEnabled   = false;  // Optional piezo chirp

int   currentPan      = MIN_PAN_ANGLE;
int   panDirection    = 1;      // +1 or -1
int   currentTiltOff  = 0;
int   tiltDirection   = 1;

String cmdBuffer      = "";

// ---------------- ULTRASONIC MEASUREMENT ----------------
float measureSingleEchoCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Timeout scaled to maxRangeCm (+ margin) so out-of-range doesn't block for 1s
  unsigned long timeoutUs = (unsigned long)(maxRangeCm / SOUND_HALF_CM_PER_US) + 2500UL;
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, timeoutUs);

  if (duration == 0) {
    return -1.0f; // Out of range / no echo
  }

  float dist = duration * SOUND_HALF_CM_PER_US;
  if (dist < 2.0f || dist > maxRangeCm) {
    return -1.0f;
  }
  return dist;
}

float measureFilteredCm() {
  if (!precisionMode) {
    return measureSingleEchoCm();
  }

  // Median-of-3 ultrasonic bursts (with tiny inter-ping gap to avoid crosstalk)
  float samples[3];
  int validCount = 0;

  for (int i = 0; i < 3; i++) {
    float d = measureSingleEchoCm();
    if (d > 0.0f) {
      samples[validCount++] = d;
    }
    if (i < 2) {
      delay(6);
    }
  }

  if (validCount == 0) {
    return -1.0f;
  }
  if (validCount == 1) {
    return samples[0];
  }
  if (validCount == 2) {
    return 0.5f * (samples[0] + samples[1]);
  }

  // Sort 3 elements and return median
  if (samples[0] > samples[1]) { float t = samples[0]; samples[0] = samples[1]; samples[1] = t; }
  if (samples[1] > samples[2]) { float t = samples[1]; samples[1] = samples[2]; samples[2] = t; }
  if (samples[0] > samples[1]) { float t = samples[0]; samples[0] = samples[1]; samples[1] = t; }
  return samples[1];
}

// ---------------- OPTIONAL BUZZER FEEDBACK ----------------
void handleBuzzer(float distanceCm) {
  if (!buzzerEnabled) return;

  if (distanceCm > 0.0f && distanceCm <= PROXIMITY_ALERT_CM) {
    int freq = map((int)distanceCm, 2, (int)PROXIMITY_ALERT_CM, 2200, 900);
    tone(BUZZER_PIN, constrain(freq, 800, 2500), 18);
  }
}

// ---------------- COMMAND PARSER ----------------
void processCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) return;

  if (cmd == "PAUSE") {
    isPaused = true;
    Serial.println("ACK:PAUSED");
  }
  else if (cmd == "RESUME") {
    isPaused = false;
    Serial.println("ACK:RESUMED");
  }
  else if (cmd == "CENTER") {
    isPaused = true;
    currentPan = 90;
    currentTiltOff = 0;
    panServo.write(currentPan);
    if (tiltEnabled) tiltServo.write(TILT_CENTER_DEG);
    Serial.println("ACK:CENTERED");
  }
  else if (cmd == "MODE:FAST") {
    precisionMode = false;
    Serial.println("ACK:MODE_FAST");
  }
  else if (cmd == "MODE:PRECISION") {
    precisionMode = true;
    Serial.println("ACK:MODE_PRECISION");
  }
  else if (cmd == "TILT:ON") {
    tiltEnabled = true;
    tiltServo.attach(TILT_SERVO_PIN);
    currentTiltOff = MIN_TILT_OFFSET;
    tiltDirection = 1;
    tiltServo.write(constrain(TILT_CENTER_DEG + currentTiltOff, 20, 160));
    Serial.println("ACK:TILT_ON");
  }
  else if (cmd == "TILT:OFF") {
    tiltEnabled = false;
    currentTiltOff = 0;
    if (tiltServo.attached()) {
      tiltServo.write(TILT_CENTER_DEG);
      delay(120);
      tiltServo.detach();
    }
    Serial.println("ACK:TILT_OFF");
  }
  else if (cmd == "BUZZER:ON") {
    buzzerEnabled = true;
    Serial.println("ACK:BUZZER_ON");
  }
  else if (cmd == "BUZZER:OFF") {
    buzzerEnabled = false;
    noTone(BUZZER_PIN);
    Serial.println("ACK:BUZZER_OFF");
  }
  else if (cmd.startsWith("RANGE:")) {
    float r = cmd.substring(6).toFloat();
    if (r >= 20.0f && r <= 400.0f) {
      maxRangeCm = r;
      Serial.print("ACK:RANGE=");
      Serial.println(maxRangeCm, 0);
    }
  }
  else if (cmd.startsWith("STEP:")) {
    int s = cmd.substring(5).toInt();
    if (s >= 1 && s <= 15) {
      panStepDeg = s;
      Serial.print("ACK:STEP=");
      Serial.println(panStepDeg);
    }
  }
}

void pollSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdBuffer.length() > 0) {
        processCommand(cmdBuffer);
        cmdBuffer = "";
      }
    } else if (cmdBuffer.length() < 48) {
      cmdBuffer += c;
    }
  }
}

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);

  panServo.attach(PAN_SERVO_PIN);
  panServo.write(90);

  if (tiltEnabled) {
    tiltServo.attach(TILT_SERVO_PIN);
    tiltServo.write(TILT_CENTER_DEG);
  }

  delay(350);
  // Smooth ramp to start angle to minimize 5V rail current spike (USB-powered SG90)
  for (int a = 90; a >= currentPan; a -= 2) {
    panServo.write(a);
    delay(12);
  }
  panServo.write(currentPan);
  delay(150);

  Serial.println("READY:BAT_ECHOLOCATION_V2");
}

// ---------------- MAIN LOOP ----------------
void loop() {
  pollSerialCommands();

  if (isPaused) {
    digitalWrite(LED_PIN, LOW);
    delay(20);
    return;
  }

  // Move servos to target angle
  panServo.write(currentPan);
  if (tiltEnabled) {
    tiltServo.write(constrain(TILT_CENTER_DEG + currentTiltOff, 20, 160));
  }

  // Allow mechanical settle before pulsing
  delay(precisionMode ? 24 : 15);

  // Measure distance
  float distanceCm = measureFilteredCm();

  // Blink onboard LED when an object is detected
  digitalWrite(LED_PIN, (distanceCm > 0.0f) ? HIGH : LOW);
  handleBuzzer(distanceCm);

  // Emit telemetry line
  if (tiltEnabled) {
    Serial.print(currentPan);
    Serial.print(",");
    Serial.print(currentTiltOff);
    Serial.print(",");
    Serial.println(distanceCm, 2);
  } else {
    Serial.print(currentPan);
    Serial.print(",");
    Serial.println(distanceCm, 2);
  }

  // Advance sweep coordinates
  currentPan += panDirection * panStepDeg;

  if (currentPan >= MAX_PAN_ANGLE) {
    currentPan = MAX_PAN_ANGLE;
    panDirection = -1;

    if (tiltEnabled) {
      currentTiltOff += tiltDirection * TILT_STEP_DEG;
      if (currentTiltOff >= MAX_TILT_OFFSET) {
        currentTiltOff = MAX_TILT_OFFSET;
        tiltDirection = -1;
      } else if (currentTiltOff <= MIN_TILT_OFFSET) {
        currentTiltOff = MIN_TILT_OFFSET;
        tiltDirection = 1;
      }
    }
  } else if (currentPan <= MIN_PAN_ANGLE) {
    currentPan = MIN_PAN_ANGLE;
    panDirection = 1;

    if (tiltEnabled) {
      currentTiltOff += tiltDirection * TILT_STEP_DEG;
      if (currentTiltOff >= MAX_TILT_OFFSET) {
        currentTiltOff = MAX_TILT_OFFSET;
        tiltDirection = -1;
      } else if (currentTiltOff <= MIN_TILT_OFFSET) {
        currentTiltOff = MIN_TILT_OFFSET;
        tiltDirection = 1;
      }
    }
  }
}

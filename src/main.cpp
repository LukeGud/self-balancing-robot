#include <Arduino.h>
#include <Preferences.h>
#include "config.h"
#include "mpu6050.h"
#include "steppers.h"
#include "test_mpu.h"
#include "test_motor.h"

// Betriebsart: 0 = Balancieren, 1 = MPU-Test, 2 = Motortest
#define MODE 0

// ---------- Reglerparameter (per Serial änderbar, "save" speichert dauerhaft) ----------
float Kp = DEFAULT_KP;
float Kd = DEFAULT_KD;
float Kv = DEFAULT_KV;
float Kx = DEFAULT_KX;
float angleOffset = 0.0f;  // Neigung, bei der der Roboter im Gleichgewicht ist

// ---------- Zustand ----------
float angle = 0.0f;        // gefilterte Neigung [Grad]
float speed = 0.0f;        // Radgeschwindigkeit [Schritte/s]
float position = 0.0f;     // zurückgelegter Weg [Schritte]
float targetAngle = 0.0f;
float steering = 0.0f;     // für spätere Lenkung: Differenz links/rechts [Schritte/s]
bool armed = false;        // Regelung freigegeben? (Befehl "go" / "stop")
bool running = false;      // Regelung aktiv (armed + aufrecht)
bool debugOut = false;
bool accComp = ACC_COMPENSATION;

// Für die Beschleunigungskompensation
float baseAccel = 0.0f;    // Radbeschleunigung im letzten Takt [m/s^2]
float angAccel = 0.0f;     // gefilterte Winkelbeschleunigung [rad/s^2]
float lastRate = 0.0f;
float corrAccAngle = 0.0f; // kompensierter Winkel aus dem Beschleunigungssensor

uint32_t wheelTestUntil = 0;  // Radtest ("fwd") läuft bis zu diesem millis()-Wert

uint32_t lastLoop = 0;
uint32_t lastPrint = 0;
int readErrors = 0;
ImuData imu;
Preferences prefs;

static float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

void stopMotors() {
  running = false;
  speed = 0;
  position = 0;
  baseAccel = 0;
  wheelTestUntil = 0;
  steppersSetSpeed(0, 0);
  steppersEnable(false);
}

void loadParams() {
  prefs.begin("balance", true);
  Kp = prefs.getFloat("kp", DEFAULT_KP);
  Kd = prefs.getFloat("kd", DEFAULT_KD);
  Kv = prefs.getFloat("kv", DEFAULT_KV);
  Kx = prefs.getFloat("kx", DEFAULT_KX);
  angleOffset = prefs.getFloat("off", 0.0f);
  prefs.end();
}

void saveParams() {
  prefs.begin("balance", false);
  prefs.putFloat("kp", Kp);
  prefs.putFloat("kd", Kd);
  prefs.putFloat("kv", Kv);
  prefs.putFloat("kx", Kx);
  prefs.putFloat("off", angleOffset);
  prefs.end();
  Serial.println(F("Gespeichert."));
}

void printParams() {
  Serial.printf("kp=%.1f kd=%.2f kv=%.5f kx=%.6f off=%.2f  acc-komp=%s  %s\n",
                Kp, Kd, Kv, Kx, angleOffset, accComp ? "an" : "aus",
                armed ? "FREIGEGEBEN" : "GESPERRT");
}

void printHelp() {
  Serial.println(F("Befehle:  go / stop   -> Regelung freigeben / sperren (nach dem Start gesperrt)"));
  Serial.println(F("          kp <w>  kd <w>  kv <w>  kx <w>  off <grad>"));
  Serial.println(F("          cal     -> aktuelle Neigung als Gleichgewichtspunkt übernehmen"));
  Serial.println(F("          save    -> Parameter dauerhaft speichern,  reset -> Standardwerte"));
  Serial.println(F("          dbg     -> Debugausgabe an/aus"));
  Serial.println(F("          fwd     -> Radtest: beide Räder 1,5 s langsam VORWÄRTS (Roboter hochheben!)"));
  Serial.println(F("          acc     -> Beschleunigungskompensation an/aus"));
  Serial.println(F("          ?       -> Hilfe"));
}

// Einfache, nicht blockierende Befehlsauswertung über den Serial-Monitor
void handleSerial() {
  static char buf[32];
  static uint8_t len = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (len < sizeof(buf) - 1) buf[len++] = c;
      continue;
    }
    if (len == 0) continue;
    buf[len] = '\0';
    len = 0;

    char cmd[8] = {0};
    float val = 0;
    int n = sscanf(buf, "%7s %f", cmd, &val);

    if      (n == 2 && !strcmp(cmd, "kp"))  Kp = val;
    else if (n == 2 && !strcmp(cmd, "kd"))  Kd = val;
    else if (n == 2 && !strcmp(cmd, "kv"))  Kv = val;
    else if (n == 2 && !strcmp(cmd, "kx"))  Kx = val;
    else if (n == 2 && !strcmp(cmd, "off")) angleOffset = val;
    else if (!strcmp(cmd, "cal"))           angleOffset = angle;
    else if (!strcmp(cmd, "dbg"))           debugOut = !debugOut;
    else if (!strcmp(cmd, "acc"))           accComp = !accComp;
    else if (!strcmp(cmd, "save"))          saveParams();
    else if (!strcmp(cmd, "go"))            armed = true;
    else if (!strcmp(cmd, "stop"))          { armed = false; stopMotors(); }
    else if (!strcmp(cmd, "reset")) {
      Kp = DEFAULT_KP; Kd = DEFAULT_KD; Kv = DEFAULT_KV; Kx = DEFAULT_KX; angleOffset = 0;
    }
    else if (!strcmp(cmd, "fwd")) {
      if (running) {
        Serial.println(F("Erst 'stop' eingeben."));
      } else {
        armed = false;
        steppersEnable(true);
        steppersSetSpeed(800, 800);  // ~0,5 U/s
        wheelTestUntil = millis() + 1500;
      }
    }
    else if (!strcmp(cmd, "?"))             { printHelp(); }
    else { Serial.println(F("Unbekannter Befehl")); printHelp(); }
    printParams();
  }
}

void setupBalance() {
  Serial.begin(115200);
  delay(200);
  steppersBegin();  // Motoren bleiben zunächst deaktiviert
  loadParams();

  if (!mpuBegin()) {
    Serial.println(F("FEHLER: MPU-6050 antwortet nicht. Verkabelung prüfen!"));
    while (true) delay(1000);
  }

  Serial.println(F("Gyro-Kalibrierung - Roboter nicht bewegen..."));
  mpuCalibrateGyro(500);

  if (mpuRead(imu)) {
    angle = imu.accAngle;
    lastRate = imu.gyroRate;
  }
  Serial.println(F("Bereit. Regelung ist GESPERRT - mit 'go' freigeben,"));
  Serial.println(F("dann Roboter aufrecht halten, die Regelung startet unter 3 Grad."));
  printHelp();
  printParams();
  lastLoop = micros();
}

void loopBalance() {
  handleSerial();

  if (wheelTestUntil && (int32_t)(millis() - wheelTestUntil) >= 0) stopMotors();

  uint32_t now = micros();
  if (now - lastLoop < LOOP_US) return;
  float dt = (now - lastLoop) * 1e-6f;
  lastLoop = now;

  if (!mpuRead(imu)) {
    if (++readErrors > 10) stopMotors();
    return;
  }
  readErrors = 0;

  // Winkelbeschleunigung aus der Gyro-Ableitung (leicht geglättet)
  angAccel = 0.7f * angAccel + 0.3f * ((imu.gyroRate - lastRate) / dt) * DEG_TO_RAD;
  lastRate = imu.gyroRate;

  // Der Beschleunigungssensor misst nicht nur die Schwerkraft, sondern auch
  // jede Beschleunigung des Sensors: die der Räder und - weil er weit oben
  // sitzt - die Kippbewegung (Höhe * Winkelbeschleunigung). Beides lässt sich
  // berechnen und abziehen. Eine Vorwärtsbeschleunigung sieht für den Sensor
  // aus wie ein Kippen nach hinten, deshalb wird sie hier addiert.
  float fwd = imu.accFwd;
  if (accComp) fwd += (baseAccel + SENSOR_HEIGHT * angAccel) / 9.81f;
  corrAccAngle = atan2f(fwd, imu.accUp) * RAD_TO_DEG;

  // Komplementärfilter: Gyro kurzfristig, Beschleunigungssensor langfristig
  angle = COMP_ALPHA * (angle + imu.gyroRate * dt) + (1.0f - COMP_ALPHA) * corrAccAngle;
  float tilt = angle - angleOffset;

  if (!running) {
    if (armed && fabsf(tilt) < RESTART_ANGLE) {
      speed = 0;
      position = 0;
      wheelTestUntil = 0;
      steppersEnable(true);
      running = true;
    }
  } else if (!armed || fabsf(tilt) > FALL_ANGLE) {
    stopMotors();
  }

  if (running) {
    // Äußerer Regelkreis: Fährt der Roboter nach vorne, muss er sich nach
    // hinten neigen, um abzubremsen (und umgekehrt).
    position += speed * dt;
    position = clampf(position, -20000.0f, 20000.0f);
    targetAngle = clampf(-(Kv * speed + Kx * position), -MAX_TARGET_ANGLE, MAX_TARGET_ANGLE);

    // Innerer Regelkreis (PD auf den Winkel) liefert eine Beschleunigung.
    // Kippt der Roboter nach vorne, beschleunigen die Räder nach vorne.
    float error = tilt - targetAngle;
    float accel = clampf(Kp * error + Kd * imu.gyroRate, -MAX_ACCEL, MAX_ACCEL);

    float newSpeed = clampf(speed + accel * dt, -MAX_SPEED, MAX_SPEED);
    baseAccel = (newSpeed - speed) / dt * M_PER_STEP;  // tatsächliche Radbeschleunigung [m/s^2]
    speed = newSpeed;
    steppersSetSpeed(speed + steering, speed - steering);
  } else {
    baseAccel = 0;
  }

  if (debugOut && millis() - lastPrint > 100) {
    lastPrint = millis();
    Serial.printf("accAngle=%6.2f korr=%6.2f angle=%6.2f tilt=%6.2f rate=%7.2f target=%5.2f speed=%6.0f %s\n",
                  imu.accAngle, corrAccAngle, angle, tilt, imu.gyroRate, targetAngle, speed,
                  running ? "RUN" : (armed ? "WARTE" : "AUS"));
  }
}

void setup() {
#if MODE == 1
  setupMpuTest();
#elif MODE == 2
  setupMotorTest();
#else
  setupBalance();
#endif
}

void loop() {
#if MODE == 1
  loopMpuTest();
#elif MODE == 2
  loopMotorTest();
#else
  loopBalance();
#endif
}

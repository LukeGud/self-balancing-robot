#include <Arduino.h>
#include "soc/gpio_reg.h"
#include "config.h"
#include "steppers.h"

// Timer-Takt: 40 kHz -> max. 20 000 Schritte/s pro Motor, Schritt-Raster 25 µs
// (feiner als vorher -> gleichmäßigere Schritte, ruhigerer Lauf bei hoher Drehzahl)
constexpr int32_t TICK_HZ = 40000;

struct Motor {
  uint32_t stepMask;
  uint32_t dirMask;
  bool invert;
  volatile int32_t speed;  // Schritte/s (vom Regler gesetzt)
  int32_t phase;           // Akkumulator
  int8_t dir;              // aktuell gesetzte Richtung (+1 / -1)
  bool pulseHigh;
};

static Motor motors[2];  // 0 = links, 1 = rechts
static hw_timer_t *timer = nullptr;

static inline void IRAM_ATTR handleMotor(Motor &m) {
  // Impuls aus dem letzten Tick beenden (Pulsbreite = 25 µs, TMC2209 braucht > 0,1 µs)
  if (m.pulseHigh) {
    REG_WRITE(GPIO_OUT_W1TC_REG, m.stepMask);
    m.pulseHigh = false;
  }

  int32_t s = m.speed;
  if (s == 0) return;

  int8_t want = s > 0 ? 1 : -1;
  if (want != m.dir) {
    // Richtung umschalten und diesen Tick keinen Schritt machen (Setup-Zeit)
    bool level = (want > 0) != m.invert;
    REG_WRITE(level ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, m.dirMask);
    m.dir = want;
    return;
  }

  // Da |s| <= TICK_HZ/2, folgen nie zwei Schritte in direkt aufeinanderfolgenden Ticks.
  m.phase += s > 0 ? s : -s;
  if (m.phase >= TICK_HZ) {
    m.phase -= TICK_HZ;
    REG_WRITE(GPIO_OUT_W1TS_REG, m.stepMask);
    m.pulseHigh = true;
  }
}

static void IRAM_ATTR onTimer() {
  handleMotor(motors[0]);
  handleMotor(motors[1]);
}

static void initMotor(Motor &m, int stepPin, int dirPin, bool invert) {
  pinMode(stepPin, OUTPUT);
  pinMode(dirPin, OUTPUT);
  digitalWrite(stepPin, LOW);
  digitalWrite(dirPin, LOW);
  m.stepMask = 1UL << stepPin;  // alle verwendeten Pins < 32
  m.dirMask = 1UL << dirPin;
  m.invert = invert;
  m.speed = 0;
  m.phase = 0;
  m.dir = 0;
  m.pulseHigh = false;
}

void steppersBegin() {
  pinMode(enPin, OUTPUT);
  digitalWrite(enPin, HIGH);  // erstmal aus

  initMotor(motors[0], stepL, dirL, INVERT_LEFT);
  initMotor(motors[1], stepR, dirR, INVERT_RIGHT);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  timer = timerBegin(1000000);  // 1 MHz
  timerAttachInterrupt(timer, &onTimer);
  timerAlarm(timer, 1000000 / TICK_HZ, true, 0);
#else
  timer = timerBegin(0, 80, true);  // 80 MHz / 80 = 1 MHz
  timerAttachInterrupt(timer, &onTimer, true);
  timerAlarmWrite(timer, 1000000 / TICK_HZ, true);
  timerAlarmEnable(timer);
#endif
}

void steppersEnable(bool on) {
  digitalWrite(enPin, on ? LOW : HIGH);
}

static int32_t clampSpeed(float v) {
  const float lim = TICK_HZ / 2;
  if (v > lim) v = lim;
  if (v < -lim) v = -lim;
  return (int32_t)v;
}

void steppersSetSpeed(float left, float right) {
  motors[0].speed = clampSpeed(left);
  motors[1].speed = clampSpeed(right);
}

#pragma once
#include <Arduino.h>

// ============================================================
//  Pins
// ============================================================
constexpr int enPin = 4;    // gemeinsamer Enable-Pin beider TMC2209 (LOW = an)
constexpr int stepR = 17;
constexpr int dirR  = 16;
constexpr int stepL = 19;
constexpr int dirL  = 18;

constexpr int SDA_PIN  = 21;
constexpr int SCL_PIN  = 22;
constexpr int MPU_ADDR = 0x68;

// ============================================================
//  Mechanik
// ============================================================
// TMC2209 im Standalone-Betrieb: MS1/MS2 beide LOW = 1/8 Microstepping.
constexpr int   stepsPerRev    = 1600;     // 200 Vollschritte * 1/8
constexpr float WHEEL_DIAMETER = 0.058f;   // [m]
constexpr float M_PER_STEP     = PI * WHEEL_DIAMETER / stepsPerRev;  // ~0,114 mm

// Abstand Radachse -> MPU-6050 [m]. BITTE NACHMESSEN!
// Wird gebraucht, um die Beschleunigung herauszurechnen, die der Sensor
// beim Vor-/Zurückkippen spürt (sitzt er weit oben, ist die groß).
constexpr float SENSOR_HEIGHT = 0.15f;

// Die Motoren sind gespiegelt eingebaut: einer muss invertiert werden, damit
// beide Räder bei positiver Geschwindigkeit nach vorne drehen.
// Kontrolle mit dem Befehl "fwd" (siehe main.cpp).
constexpr bool INVERT_LEFT  = true;
constexpr bool INVERT_RIGHT = false;

// 6000 Schritte/s = 3,75 U/s = ~0,68 m/s. Der 17HS4023 ist ein recht kleiner
// Motor - bei hoher Drehzahl bricht das Drehmoment ein. Verliert er Schritte,
// diese Werte senken.
constexpr float MAX_SPEED = 6000.0f;   // Schritte/s
constexpr float MAX_ACCEL = 40000.0f;  // Schritte/s^2 (~4,6 m/s^2)

// ============================================================
//  Einbaulage des MPU-6050
// ============================================================
// Achsen: 0 = X, 1 = Y, 2 = Z
// Platine flach, Z nach oben. Liegt die Y-Achse parallel zur Radachse
// (X zeigt nach vorne), passen die Werte unten.
// Liegt dagegen X parallel zur Radachse: ACC_FWD_AXIS = 1, GYRO_PITCH_AXIS = 0.
// Kontrolle mit "dbg": Roboter nach VORNE kippen ->
// "accAngle", "angle" und "rate" müssen POSITIV werden.
constexpr int   ACC_FWD_AXIS    = 0;
constexpr int   ACC_UP_AXIS     = 2;
constexpr int   GYRO_PITCH_AXIS = 1;
constexpr float ACC_FWD_SIGN    = -1.0f;
constexpr float ACC_UP_SIGN     =  1.0f;
constexpr float GYRO_SIGN       =  1.0f;

// ============================================================
//  Regelung
// ============================================================
constexpr uint32_t LOOP_US    = 5000;    // 200 Hz Regeltakt
constexpr float    COMP_ALPHA = 0.995f;  // Komplementärfilter (Gyro-Anteil), Zeitkonstante ~1 s

// Bewegungsbeschleunigungen aus dem Beschleunigungssensor herausrechnen
// (Radbeschleunigung + Kippbewegung des hoch montierten Sensors).
constexpr bool ACC_COMPENSATION = true;

constexpr float FALL_ANGLE       = 40.0f; // darüber: Motoren aus
constexpr float RESTART_ANGLE    = 3.0f;  // darunter: Regelung startet wieder
constexpr float MAX_TARGET_ANGLE = 8.0f;  // max. Neigung, die die Geschwindigkeitsregelung vorgibt

// Startwerte der Regler (per Serial-Monitor änderbar, mit "save" dauerhaft speichern).
// Zur Orientierung: Kp muss deutlich über ~1500 liegen, sonst reicht die
// Beschleunigung nicht, um die Erdanziehung auszugleichen (9,81 m/s^2 pro rad
// = ~1500 Schritte/s^2 pro Grad bei diesen Rädern).
constexpr float DEFAULT_KP = 3500.0f;   // (Schritte/s^2) pro Grad
constexpr float DEFAULT_KD = 150.0f;    // (Schritte/s^2) pro Grad/s
constexpr float DEFAULT_KV = 0.0015f;   // Grad pro (Schritte/s)
constexpr float DEFAULT_KX = 0.0001f;   // Grad pro Schritt (Positionshaltung)

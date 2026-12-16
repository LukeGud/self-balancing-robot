#pragma once
#include <stdint.h>

// Schrittimpulse werden per Hardware-Timer-Interrupt erzeugt,
// damit der Regelkreis nicht blockiert wird.
void steppersBegin();
void steppersEnable(bool on);
void steppersSetSpeed(float left, float right);  // Schritte/s, positiv = vorwärts

#pragma once

struct ImuData {
  float accFwd;    // Beschleunigung in Fahrtrichtung [g], vorne kippen = positiv
  float accUp;     // Beschleunigung nach oben [g], aufrecht ~ +1
  float accAngle;  // Neigung nur aus dem Beschleunigungssensor [Grad], vorne = positiv
  float gyroRate;  // Drehrate um die Radachse [Grad/s], nach vorne kippen = positiv
};

bool mpuBegin();
void mpuCalibrateGyro(int samples);
bool mpuRead(ImuData &out);

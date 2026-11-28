#include "control.h"
using namespace leveling;

// 0 = P, 1 = PI, 2 = PID. Change this to compare controllers.
// This sketch runs a virtual plant and virtual angle sensor on an Arduino.
// No real servo, sensor, or hardware wiring is used.
constexpr int MODE = 2;
Experiment experiment(MODE);
int sampleIndex = 0;
unsigned long nextTick;

void setup() {
  Serial.begin(115200);
  Serial.println(F("mode,time_s,base_deg,angle_deg,measured_deg,filtered_deg,command_deg"));
  nextTick = millis();
}
void loop() {
  if (sampleIndex >= samples) return;
  if ((long)(millis() - nextTick) < 0) return;
  nextTick += 20;
  Row r = experiment.step(sampleIndex++);
  Serial.print(modeName(MODE)); Serial.print(',');
  Serial.print(r.time, 3); Serial.print(',');
  Serial.print(r.base, 4); Serial.print(',');
  Serial.print(r.angle, 4); Serial.print(',');
  Serial.print(r.measured, 4); Serial.print(',');
  Serial.print(r.filtered, 4); Serial.print(',');
  Serial.println(r.command, 4);
}

#include <Arduino.h>
#include "main.h"
#include "test_drive.h"

uint32_t average_completed[10];
int loop_count = 0;
// ---------- Auto drive (test only) ----------
const bool AUTO_DRIVE = false;

AutoAxis autoAxes[3] = {
  {  50, 106, 0, 1, 0 },   // Bridge:  106 clicks
  { 100,  40, 0, 1, 0 },   // Trolley:  40 clicks
  { 200,  20, 0, 1, 0 },   // Hoist:    20 clicks
};

void autoDrive() 
{
  if (!AUTO_DRIVE || millis() < 5000) return;
  for (int i = 0; i < 3; i++) {
    AutoAxis& a = autoAxes[i];
    if (a.clicks == 0 || millis() - a.last < a.clickMs) continue;
    a.last = millis();
    portENTER_CRITICAL(&encMux);
    encs[i].raw += 4 * a.dir;        // 4 counts = one click
    portEXIT_CRITICAL(&encMux);
    a.count += a.dir;
    if (a.count == a.clicks || a.count == 0) a.dir = -a.dir;   // turn around at each end
  }
}

double average_complete_loop(uint32_t start) {
  const uint32_t completed = millis() - start;

  average_completed[loop_count % 10] = completed;
  loop_count++;

  double average = 0;
  for (int i = 0; i < 10; i++) {
    average = average + average_completed[i];
  }
  return average / 10;
 }
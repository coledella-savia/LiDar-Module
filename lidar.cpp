#include <Arduino.h>
#include <main.h>
#include "lidar.h"

// ---------- Lidar chip settings ----------
// Send "bridge,trolley,hoist", get back 120 distances
const int LIDAR_RX = 16;                  // TX
const int LIDAR_TX = 17;                  // RX
const uint32_t SCAN_PERIOD_MS = 100;      // ask for a scan 10 times a second
const uint32_t LIDAR_TIMEOUT_MS = 500;    // ask again if no answer by then
const long START_MM[3] = { 0, 60, 620 }; // where each axis starts (bridge, trolley, hoist)

QueueHandle_t scanQueue;                  // holds lidar scan

void readLidar() 
{
  static char line[700];             
  static int len = 0;
  static bool waiting = false;
  static uint32_t askedAt = 0;         // When the last scan was sent
  static long sent[3];                   // positions the scan was taken at

  // Ask for a scan
  uint32_t now = millis();
  // Check to see if it is time to ask for another scan
  if ((!waiting && now - askedAt >= SCAN_PERIOD_MS) || (waiting && now - askedAt >= LIDAR_TIMEOUT_MS)) {
    for (int i = 0; i < 3; i++) sent[i] = axisMm(i);
    // Sent encoder distances
    Serial2.printf("%ld,%ld,%ld\n", sent[0], sent[1], sent[2]);
    askedAt = now;
    waiting = true;
    len = 0;
  }

  // Read Uart
  while (Serial2.available()) {
    // Reads a character from UART
    char c = (char)Serial2.read();
    // Keeps checking until end of line
    if (c == '\n') {
      line[len] = '\0';
      static ScanMsg msg;
      // Builds JSON file
      snprintf(msg.json, sizeof(msg.json),
               "{\"bridge_mm\": %ld, \"trolley_mm\": %ld, \"hoist_mm\": %ld, "
               "\"start_angle_cdeg\": -6000, \"dist_mm\": [%s]}",
               sent[0], sent[1], sent[2], line);
      // Add to queue
      xQueueOverwrite(scanQueue, &msg);   // keep only the newest scan
      waiting = false;
      len = 0;
    } else if (len < (int)sizeof(line) - 1) {
      // Add character to the line
      line[len++] = c;
    }
  }
}
// Cole Della-Savia
// Lidar Crane Module

#include <Arduino.h>
#include "test_drive.h"
#include "mqtt.h"
#include "main.h"
#include "lidar.h"

// Creates 3 encoder objects
Encoder encs[3] = {
  { "Bridge", 32, 33, 25, 0, 0, 0, HIGH, 0, 0 },
  { "Trolley", 26, 27, 14, 0, 0, 0, HIGH, 0, 0 },
  { "Hoist", 18, 19, 21, 0, 0, 0, HIGH, 0, 0 },
};

// Look up table to tell the interrupt which way the encoder turned
// Uses the pin's previous state and new state
// Returns +1 for forward, -1 backward or 0 no movement
static const int8_t QDEC[16] = {
   0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
   0, +1, -1,  0
};

// Creates a spinlock
// main and interrupt tale turns with the shared encoder counters
// Starts unlocked
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;

// Interrupt table for encoders
void IRAM_ATTR encoderISR(void* arg) {
  // Cast Encoder type onto the unknown pointer object
  Encoder* e = static_cast<Encoder*>(arg);
  // Reads CLK and DT
  uint8_t s = (digitalRead(e->clk) << 1) | digitalRead(e->dt);
  // Grab the lock
  portENTER_CRITICAL_ISR(&encMux);
  // Look up direction to turn
  e->raw += QDEC[(e->state << 2) | s];
  // Saves the state
  // Encoder cannot have negative position
  if (e->raw < 0) e->raw = 0;
  e->state = s;
  portEXIT_CRITICAL_ISR(&encMux);
}

void setup() {
  Serial.begin(115200);
  // Set all three pins as input with pulls-ups
  // Reads as HIGH until encoder or button pulls them LOW
  for (auto& e : encs) {
    pinMode(e.clk, INPUT_PULLUP);
    pinMode(e.dt,  INPUT_PULLUP);
    pinMode(e.sw,  INPUT_PULLUP);
    e.state = (digitalRead(e.clk) << 1) | digitalRead(e.dt);
    attachInterruptArg(digitalPinToInterrupt(e.clk), encoderISR, &e, CHANGE);
    attachInterruptArg(digitalPinToInterrupt(e.dt),  encoderISR, &e, CHANGE);
  }
  Serial.println("3-encoder ready");

  // Set Uart Buffer Size
  Serial2.setRxBufferSize(1024);
  Serial2.begin(115200, SERIAL_8N1, LIDAR_RX, LIDAR_TX);

  // RTOS queue that holds one scan
  scanQueue = xQueueCreate(1, sizeof(ScanMsg));
  //  Starts a new FreeRTOS task function
  xTaskCreatePinnedToCore(networkTask, "network", 8192, nullptr, 1, nullptr, 0);
}

// Converts encoder position to mm
uint32_t calculate_wheel_distance(Encoder *e) {
  return (e->position * ((3.14 * 60) / 20));
}

// Position of an axis in mm, including where it starts
long axisMm(int i) 
{
  return (long)(int32_t)encs[i].distance_from_start + START_MM[i];
}

void loop() {
  const uint32_t now = millis();
  autoDrive();

  for (auto& e : encs) {
    // --- Rotation ---
    portENTER_CRITICAL(&encMux); // Cannot change halfway through being read
    int32_t raw = e.raw;
    portEXIT_CRITICAL(&encMux);
    
    int32_t detents = raw / 4;   // 4 transitions per detent
    if (detents != e.position) {
      e.position = detents;
      e.distance_from_start = calculate_wheel_distance(&e);
      Serial.printf("%s  pos=%ld distance=%d mm\n", e.name, (long)e.position, e.distance_from_start);
    }

  }

  readLidar();
  //Serial.print("Average Loop");
  //Serial.println(average_complete_loop(now)); // Tests Average Loop speed over 10 iterations
  delay(2);
}

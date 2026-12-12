// Send:    bridge_mm,trolley_mm,hoist_mm\n 
// Returns: 120 distances in mm, comma separated, then \n
// The scanner hangs 1000 mm above the floor

#include "wokwi-api.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NUM_BINS    120
#define MOUNT_H_MM  1000.0f
#define MIN_MM      50
#define MAX_MM      2000
#define NOISE_MM    10       // readings wobble by up to +/- this much

// A box in the bay, in mm. run = along the runway (bridge), across = along the bridge (trolley)
typedef struct { float run0, run1, across0, across1, height; } box_t;

static const box_t BOXES[] = {
  { 200, 450, 620, 800, 350 },   // Box A
  { 600, 850, 100, 350, 200 },   // Box B
  {  50, 150, 400, 450, 550 },   // Box C (tall, narrow)
};
// Check for number of boxes in the bay
#define NUM_BOXES (sizeof(BOXES) / sizeof(BOXES[0]))


// Create an object for chips state
typedef struct {
  uart_dev_t uart;
  char line[64];                 // the request being received
  int  len;
  char reply[NUM_BINS * 5 + 2];
  bool sending;
} chip_state_t;

// Distance along a beam, degrees from straight down, from the scanner at (run, across)
static float cast_beam(float run, float across, float deg) {
  // Beam direction
  float a = deg * 3.14159265f / 180.0f; // degrees to radians
  float s = sinf(a), c = cosf(a);
  float best = MOUNT_H_MM / c;                       // the floor

  for (unsigned k = 0; k < NUM_BOXES; k++) {
    const box_t* b = &BOXES[k];

    // Check each box
    if (run < b->run0 || run >= b->run1) continue;   // box isn't under this slice

    // Where the beam is inside the box's across range
    float t_in, t_out;
    if (fabsf(s) < 1e-6f) {
      if (across < b->across0 || across >= b->across1) continue;
      t_in = 0; t_out = 1e9f;
    } else {
      float t1 = (b->across0 - across) / s, t2 = (b->across1 - across) / s;
      t_in  = t1 < t2 ? t1 : t2;
      t_out = t1 < t2 ? t2 : t1;
    }
    // below the box's top
    float t_top = (MOUNT_H_MM - b->height) / c;
    float enter = t_in > t_top ? t_in : t_top;
    if (enter < 0) enter = 0;
    if (enter <= t_out && enter < best) best = enter;
  }
  return best;
}

// Works out all 120 distances and starts sending them
static void answer(chip_state_t* chip) {
  long bridge = 0, trolley = 0, hoist = 0;
  // Read received distances from encoders
  if (sscanf(chip->line, "%ld,%ld,%ld", &bridge, &trolley, &hoist) < 2) {
    printf("Lidar: bad request \"%s\"\n", chip->line);
    return;
  }

  int n = 0;
  // Go through every bin
  for (int i = 0; i < NUM_BINS; i++) {
    int d = 0;
    if (i != 61 && i != 62) {                        // the hook blocks these two bins
      float deg = -59.5f + i;
      // Find the beam for bridge, trolley position
      d = (int)lroundf(cast_beam((float)bridge, (float)trolley, deg));
      d += rand() % (2 * NOISE_MM + 1) - NOISE_MM;
      if (d < MIN_MM || d > MAX_MM) d = 0;
    }
    // Adds distance to reply
    n += sprintf(chip->reply + n, i < NUM_BINS - 1 ? "%d," : "%d\n", d);
  }

  chip->sending = true;                              // cleared when the write is done
  if (!uart_write(chip->uart, (uint8_t*)chip->reply, n)) chip->sending = false;
}

// Sensor receives distances
static void on_rx(void* user_data, uint8_t byte) {
  chip_state_t* chip = (chip_state_t*)user_data;
  if (byte == '\r') return;
  if (byte == '\n') {
    chip->line[chip->len] = '\0';
    chip->len = 0;
    if (!chip->sending) answer(chip);   
    return;
  }
  // Adds character to received line
  if (chip->len < (int)sizeof(chip->line) - 1) chip->line[chip->len++] = (char)byte;
}

static void on_write_done(void* user_data) {
  ((chip_state_t*)user_data)->sending = false;
}

// Init the lidar chip
void chip_init(void) {
  chip_state_t* chip = calloc(1, sizeof(chip_state_t));
  // Setup UART
  const uart_config_t config = {
    .tx = pin_init("TX", INPUT_PULLUP),
    .rx = pin_init("RX", INPUT),
    .baud_rate = 115200,
    .rx_data = on_rx,
    .write_done = on_write_done,
    .user_data = chip,
  };
  chip->uart = uart_init(&config);
  printf("Lidar ready\n");
}

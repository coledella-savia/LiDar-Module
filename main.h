#ifndef main_h
#define main_h

// Defines encoder object
struct Encoder {
  const char* name;
  uint8_t clk, dt, sw;
  volatile int32_t raw;     // Count every valid signal change
  volatile uint8_t state;   // The last reading of the two pins
  int32_t position;         // detents (raw / 4)
  bool lastBtn;
  uint32_t lastBtnChange;
  uint32_t distance_from_start;
};

long axisMm(int i);
struct ScanMsg { char json[1024]; };
extern Encoder encs[3];
extern portMUX_TYPE encMux;

#endif
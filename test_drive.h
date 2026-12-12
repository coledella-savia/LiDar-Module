#ifndef test_drive_h
#define test_drive.h

void autoDrive();

double average_complete_loop(uint32_t now);

struct AutoAxis {
  uint32_t clickMs;   // time per click
  int clicks;         // clicks each way (0 = leave this encoder alone)
  int count;          // clicks from the start
  int dir;            // +1 or -1
  uint32_t last;      // time of the last click
};


#endif
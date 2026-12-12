#ifndef lidar_h
#define lidar_h

void readLidar();

extern const int LIDAR_RX;                  // TX
extern const int LIDAR_TX;                  // RX
extern const long START_MM[3];
extern QueueHandle_t scanQueue;

#endif
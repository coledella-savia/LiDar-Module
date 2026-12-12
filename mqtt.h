#ifndef mqtt_h
#define mqtt_h

void ConnectToWiFi();
void SetupMqtt();
void maintainMqtt();
void publishScan();
void networkTask(void*);

#endif
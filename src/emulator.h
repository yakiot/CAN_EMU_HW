#pragma once

#include "constant.h"

extern float engineRpm;
extern float vehicleSpeed;
extern double fuelLevel;
extern double keyVoltage;
extern double odometerKm;
extern double engineHours;
extern char vin[18];
extern bool vinDirty;

void recordCanFrame(uint32_t id, bool extended, bool remote);
void processJ1939();
void processOBDII();

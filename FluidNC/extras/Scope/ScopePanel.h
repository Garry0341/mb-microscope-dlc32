#pragma once

class Channel;

bool scopeQueue(const char* command, float jogAcceleration = 0);
float scopeRequestedJogAcceleration(const Channel& channel);
bool scopeReleased();
bool scopeStopped();
void scopeStop();
void scopeClearStop();
void scopeBeep();
unsigned scopeAlarm();
unsigned scopeLastError();
unsigned scopeRevision();
bool scopeHomeAvailable(int axis);
unsigned scopeHomedAxes();
bool scopeLampBound();
int scopeLampPercent();
bool scopeSetLamp(int percent);
void scopePanelInit();
void scopePanelUpdate();

#ifndef REMOTE_H
#define REMOTE_H

#include <Arduino.h>

void remoteBegin();      // start SoftAP + web server
void remoteEnd();        // stop server + AP
void remoteLoop();       // call from loop(): broadcast status/waveform
int  remoteClientCount();

#endif

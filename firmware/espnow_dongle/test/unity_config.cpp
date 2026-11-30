#include "unity_config.h"

#include <Arduino.h>

void unityOutputStart(unsigned long baudrate) { Serial.begin(baudrate); }
void unityOutputChar(unsigned int c) { Serial.write(c); }
void unityOutputFlush(void) { Serial.flush(); }
void unityOutputComplete(void) { Serial.flush(); }

extern "C" void setUp(void) {}
extern "C" void tearDown(void) {}

#pragma once
#include "configuration.h"
#ifdef L1S_AT6668
#include <Arduino.h>

// AT6668 (M5 Unit GPS SMA / U190) QZSS L1S line parser sharing the standard GPS UART.
class At6668L1s
{
  public:
    static void applySettings();
    static bool receptionOn();
    static uint8_t postingChannel();
    static bool setReceptionEnabled(bool enabled);
    static bool setPostingChannel(uint8_t channel);

    static void sendInit(Stream &serial);
    static bool initStale();
    static void feedByte(uint8_t byte);
    static bool uranus6Detected();
};

#endif // L1S_AT6668

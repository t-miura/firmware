#pragma once
static bool feed(uint8_t c)
{
    uartBytes++;
    static uint8_t b[60];
    static unsigned i = 0;
    static bool esc = false;
#if GPS_DEBUG
    // Each payload and checksum byte can carry a 0x77 escape prefix.
    static uint8_t wire[6 + 2 * (36 + 1) + 2];
    static unsigned wireLen = 0;
#endif
    if (!i) {
        if (c == 4) {
            i = 1;
#if GPS_DEBUG
            wireLen = 0;
#endif
        }
        return i != 0;
    }
    if (i == 1) {
        i = c == 36 ? 2 : c == 4 ? 1 : 0;
        esc = false;
#if GPS_DEBUG
        wireLen = 0;
#endif
        return i != 0;
    }
#if GPS_DEBUG
    if (wireLen && wireLen < sizeof(wire))
        wire[wireLen++] = c;
#endif
    const unsigned end = i >= 6 ? 7 + b[4] : 60;
    if (i >= 6 && i < end) {
        if (esc) {
            c ^= 255;
            esc = false;
        } else if (c == 119) {
            esc = true;
            return true;
        }
    }
    b[i++] = c;
    if (i == 6 && (b[5] || b[4] > 50)) {
        i = 0;
        esc = false;
#if GPS_DEBUG
        wireLen = 0;
#endif
        return true;
    }
#if GPS_DEBUG
    if (i == 6 && b[2] == 225 && b[3] == 7 && b[4] == 36) {
        std::memcpy(wire, b, 6);
        wireLen = 6;
    }
#endif
    if (i != end + 2)
        return true;
    i = 0;
    esc = false;
    bool validFrame = (b[end] == 170 && b[end + 1] == 68);
    if (validFrame) {
        uint8_t x = 0;
        for (unsigned j = 2; j < end; j++)
            x ^= b[j];
        validFrame = (x == 0);
    }
#if GPS_DEBUG
    if (wireLen && b[2] == 225 && b[3] == 7 && b[4] == 36 && (!validFrame || b[7] == 43 || b[7] == 44)) {
        char hex[2 * sizeof(wire) + 1];
        formatGpsHex(wire, wireLen, hex);
        LOG_DEBUG_GPS("AG3335 UART 0x07E1 MT%u PRN%u %s raw: %s", static_cast<unsigned>(b[7]), static_cast<unsigned>(b[6]),
                      validFrame ? "valid" : "invalid", hex);
    }
    wireLen = 0;
#endif
    if (!validFrame) {
        framesBad++;
        return true;
    }
    if (b[2] == 225 && b[3] == 7 && b[4] == 36) {
        frames2017++;
        hasFrameMs = true;
        lastFrameMs = Time::getMillis();
        if (b[7] == 43 || b[7] == 44)
            report(b[7], b[6], b + 14);
    }
    return true;
}

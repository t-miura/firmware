#pragma once
static bool feed(uint8_t c)
{
    uartBytes++;
    static uint8_t b[60];
    static unsigned i = 0;
    static bool esc = false;
    if (!i) {
        if (c == 4)
            i = 1;
        return i != 0;
    }
    if (i == 1) {
        i = c == 36 ? 2 : c == 4 ? 1 : 0;
        esc = false;
        return i != 0;
    }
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
        return true;
    }
    if (i != end + 2)
        return true;
    i = 0;
    esc = false;
    if (b[end] != 170 || b[end + 1] != 68) {
        framesBad++;
        return true;
    }
    uint8_t x = 0;
    for (unsigned j = 2; j < end; j++)
        x ^= b[j];
    if (x) {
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

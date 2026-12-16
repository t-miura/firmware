#pragma once
static constexpr uint32_t DEBUG_WAIT_MS = 1200;
static uint8_t parserBuf[60];
static unsigned parserIdx = 0;
static bool parserEsc = false;
static unsigned parserSkipBytes = 0;
static bool pendingValid = false;
static uint8_t pendingMt = 0;
static uint8_t pendingPrn = 0;
static uint8_t pendingData[27] = {};
static uint32_t pendingSinceMs = 0;
#if GPS_DEBUG
// Each payload and checksum byte can carry a 0x77 escape prefix.
static uint8_t parserWire[6 + 2 * (36 + 1) + 2];
static unsigned parserWireLen = 0;
#endif

static void resetParser()
{
    parserIdx = 0;
    parserEsc = false;
    parserSkipBytes = 0;
    pendingValid = false;
#if GPS_DEBUG
    parserWireLen = 0;
#endif
}

static bool matchesPending(const uint8_t *frame)
{
    if (!pendingValid || frame[7] != pendingPrn || frame[9] != pendingMt || Throttle::hasElapsed(pendingSinceMs, DEBUG_WAIT_MS))
        return false;
    // In 0x0C04 the same 212-bit body starts in the low nibble of byte 14.
    for (unsigned k = 0; k < 26; ++k) {
        if (static_cast<uint8_t>((frame[14 + k] << 4) | (frame[15 + k] >> 4)) != pendingData[k])
            return false;
    }
    return ((frame[40] ^ (pendingData[26] >> 4)) & 0x0F) == 0;
}

static bool feed(uint8_t c)
{
    uartBytes++;
    if (parserSkipBytes) {
        if (parserSkipBytes > 2 && !parserEsc && c == 119) {
            parserEsc = true;
            return true;
        }
        parserEsc = false;
        if (--parserSkipBytes == 0)
            parserIdx = 0;
        return true;
    }
    if (!parserIdx) {
        if (c == 4) {
            parserBuf[0] = 4;
            parserIdx = 1;
#if GPS_DEBUG
            parserWireLen = 0;
#endif
        }
        return parserIdx != 0;
    }
    if (parserIdx == 1) {
        if (c == 36) {
            parserBuf[1] = 36;
            parserIdx = 2;
        } else {
            parserIdx = c == 4 ? 1 : 0;
        }
        parserEsc = false;
#if GPS_DEBUG
        parserWireLen = 0;
#endif
        return parserIdx != 0;
    }
#if GPS_DEBUG
    if (parserWireLen && parserWireLen < sizeof(parserWire))
        parserWire[parserWireLen++] = c;
#endif
    const unsigned end = parserIdx >= 6 ? 7 + parserBuf[4] : 60;
    if (parserIdx >= 6 && parserIdx < end) {
        if (parserEsc) {
            c ^= 255;
            parserEsc = false;
        } else if (c == 119) {
            parserEsc = true;
            return true;
        }
    }
    parserBuf[parserIdx++] = c;
    if (parserIdx == 6 && (parserBuf[5] || parserBuf[4] > 50)) {
        const bool isFrame2017 = parserBuf[2] == 225 && parserBuf[3] == 7;
        if (isFrame2017)
            pendingValid = false;
        const unsigned payloadSize = parserBuf[4] | (static_cast<unsigned>(parserBuf[5]) << 8);
        if (!isFrame2017 && payloadSize <= 4096)
            parserSkipBytes = payloadSize + 3;
        parserIdx = 0;
        parserEsc = false;
#if GPS_DEBUG
        parserWireLen = 0;
#endif
        return true;
    }
#if GPS_DEBUG
    if (parserIdx == 6 && parserBuf[2] == 225 && parserBuf[3] == 7 && parserBuf[4] == 36) {
        std::memcpy(parserWire, parserBuf, 6);
        parserWireLen = 6;
    }
#endif
    if (parserIdx != end + 2)
        return true;
    parserIdx = 0;
    parserEsc = false;
    bool validFrame = (parserBuf[end] == 170 && parserBuf[end + 1] == 68);
    if (validFrame) {
        uint8_t x = 0;
        for (unsigned j = 2; j < end; j++)
            x ^= parserBuf[j];
        validFrame = (x == 0);
    }
#if GPS_DEBUG
    if (parserWireLen && parserBuf[2] == 225 && parserBuf[3] == 7 && parserBuf[4] == 36 &&
        (!validFrame || parserBuf[7] == 43 || parserBuf[7] == 44)) {
        char hex[2 * sizeof(parserWire) + 1];
        formatGpsHex(parserWire, parserWireLen, hex);
        LOG_DEBUG_GPS("AG3335 UART 0x07E1 MT%u PRN%u %s raw: %s", static_cast<unsigned>(parserBuf[7]),
                      static_cast<unsigned>(parserBuf[6]), validFrame ? "valid" : "invalid", hex);
    }
    parserWireLen = 0;
#endif
    if (!validFrame) {
        if (parserBuf[2] == 225 && parserBuf[3] == 7)
            pendingValid = false;
        framesBad++;
        return true;
    }
    // Only a matching 0x0C04 with zero status releases the report to the decoder and dedup cache.
    if (parserBuf[2] == 4 && parserBuf[3] == 12 && parserBuf[4] == 36 && matchesPending(parserBuf)) {
        if (parserBuf[8] == 0) {
            report(pendingMt, pendingPrn, pendingData);
        } else {
            rejected++;
            LOG_DEBUG_GPS("AG3335 L1S dropped MT%u PRN%u status=0x%02x", static_cast<unsigned>(pendingMt),
                          static_cast<unsigned>(pendingPrn), static_cast<unsigned>(parserBuf[8]));
        }
        pendingValid = false;
    } else if (parserBuf[2] == 225 && parserBuf[3] == 7) {
        pendingValid = false;
        if (parserBuf[4] == 36) {
            frames2017++;
            hasFrameMs = true;
            lastFrameMs = Time::getMillis();
            if (parserBuf[6] != 0 && (parserBuf[7] == 43 || parserBuf[7] == 44)) {
                pendingMt = parserBuf[7];
                pendingPrn = parserBuf[6];
                std::memcpy(pendingData, parserBuf + 14, sizeof(pendingData));
                pendingSinceMs = Time::getMillis();
                pendingValid = true;
            }
        }
    }
    return true;
}

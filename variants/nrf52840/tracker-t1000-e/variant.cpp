/*
  Copyright (c) 2014-2015 Arduino LLC.  All right reserved.
  Copyright (c) 2016 Sandeep Mistry All right reserved.
  Copyright (c) 2018, Adafruit Industries (adafruit.com)

  This library is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.

  This library is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
  See the GNU Lesser General Public License for more details.

  You should have received a copy of the GNU Lesser General Public
  License along with this library; if not, write to the Free Software
  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
*/

#include "variant.h"
#include "nrf.h"
#include "wiring_constants.h"
#include "wiring_digital.h"

#ifdef T1000E_GNSS_BRIDGE
#include "Arduino.h"
#include "Throttle.h"
#include "UptimeClock.h"
#include "power/PowerHAL.h"
#include <algorithm>
#endif

const uint32_t g_ADigitalPinMap[] = {
    // P0
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31,

    // P1
    32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47};

void initVariant()
{
    pinMode(PIN_3V3_EN, OUTPUT);
    digitalWrite(PIN_3V3_EN, HIGH);

    pinMode(PIN_3V3_ACC_EN, OUTPUT);
    digitalWrite(PIN_3V3_ACC_EN, HIGH);

    pinMode(T1000X_SENSOR_EN_PIN, OUTPUT);
    digitalWrite(T1000X_SENSOR_EN_PIN, HIGH);

    pinMode(BUZZER_EN_PIN, OUTPUT);
    digitalWrite(BUZZER_EN_PIN, HIGH);

    pinMode(PIN_GPS_EN, OUTPUT);
    digitalWrite(PIN_GPS_EN, GPS_EN_ACTIVE);

    pinMode(GPS_VRTC_EN, OUTPUT);
    digitalWrite(GPS_VRTC_EN, HIGH);

    pinMode(PIN_GPS_RESET, OUTPUT);
    digitalWrite(PIN_GPS_RESET, !GPS_RESET_MODE);

    pinMode(GPS_SLEEP_INT, OUTPUT);
    digitalWrite(GPS_SLEEP_INT, HIGH);

    pinMode(GPS_RTC_INT, OUTPUT);
    digitalWrite(GPS_RTC_INT, LOW);

    pinMode(GPS_RESETB_OUT, INPUT_PULLUP);
}

#ifdef T1000E_GNSS_BRIDGE
namespace
{
constexpr uint32_t GNSS_BRIDGE_USB_BAUD = 460800;
constexpr uint32_t GNSS_BRIDGE_STARTUP_MS = 8000;

void relayGnssBytes(Stream &source, Stream &destination)
{
    uint8_t bytes[64];
    const int count = std::min<int>({source.available(), destination.availableForWrite(), sizeof(bytes)});
    int read = 0;
    for (; read < count; ++read) {
        const int byte = source.read();
        if (byte < 0)
            break;
        bytes[read] = static_cast<uint8_t>(byte);
    }
    if (read)
        destination.write(bytes, read);
}
} // namespace

void earlyInitVariant()
{
    if (!powerHAL_isVBUSConnected())
        return;

    Serial.begin(GPS_BAUDRATE);
    const uint32_t started = Time::getMillis();
    while (!(Serial && Serial.baud() == GNSS_BRIDGE_USB_BAUD)) {
        if (!powerHAL_isVBUSConnected() || Throttle::hasElapsed(started, GNSS_BRIDGE_STARTUP_MS))
            return;
        delay(5);
    }

    Serial1.begin(GPS_BAUDRATE);
    digitalWrite(GPS_RTC_INT, HIGH);
    delay(3);
    digitalWrite(GPS_RTC_INT, LOW);
    delay(50);
    digitalWrite(GPS_SLEEP_INT, LOW);
    Serial1.print("$PAIR382,1*2E\r\n");
    Serial.print("T1000E GNSS BRIDGE\r\n");
    Serial.flush();
    while (powerHAL_isVBUSConnected() && Serial && Serial.baud() == GNSS_BRIDGE_USB_BAUD) {
        relayGnssBytes(Serial, Serial1);
        relayGnssBytes(Serial1, Serial);
        Serial.flush();
        delay(1);
    }

    Serial1.print("$PAIR382,0*2F\r\n");
    Serial1.flush();
    NVIC_SystemReset();
}
#endif

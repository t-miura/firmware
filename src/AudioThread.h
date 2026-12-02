#pragma once
#include "PowerFSM.h"
#include "SPILock.h"
#include "UptimeClock.h"
#include "concurrency/OSThread.h"
#include "configuration.h"
#include "main.h"
#include "mesh/Throttle.h"
#include "sleep.h"
#include <memory>

#ifdef HAS_I2S
#include "mesh/generated/meshtastic/rtttl.pb.h"
#include <AudioFileSourcePROGMEM.h>
#include <AudioGeneratorRTTTL.h>
#include <AudioOutputI2S.h>
#include <ESP8266SAM.h>
#include <cstring>

#if !MESHTASTIC_EXCLUDE_RTTTL && !MESHTASTIC_EXCLUDE_EXTERNALNOTIFICATION
extern meshtastic_RTTTLConfig rtttlConfig;
#endif

// A board with an I2S amplifier opts in by defining AUDIO_AMP_ENABLE(on) in its variant.h to power the
// amp on/off around playback (e.g. an enable pin on an I/O expander). The includes below expose the
// expander instances (io / mcpIoExpander) those macros typically reference.
#ifdef USE_PCA95X5
#include PCA95X5_INC
extern PCA95X5_CLS io;
#endif

#ifdef USE_MCP23017
#include "platform/esp32/ExtensionIOMCP23017.h"
#endif

#define AUDIO_THREAD_INTERVAL_MS 100

#ifndef AUDIO_OUTPUT_GAIN
#define AUDIO_OUTPUT_GAIN 0.2f
#endif

#ifndef AUDIO_MAX_RTTTL_GAIN
#define AUDIO_MAX_RTTTL_GAIN 1.0f
#endif

class AudioThread : public concurrency::OSThread
{
  public:
    AudioThread() : OSThread("Audio")
    {
        initOutput();
#ifdef ARCH_ESP32
        preflightObserver.observe(&preflightSleep);
#endif
    }

    void beginRttl(const void *data, uint32_t len)
    {
        const float gain = rtttlGain(data, len);
        ampEnable(gain > 0.0f);
        setCPUFast(true);
        audioOut->SetGain(gain);
        rtttlFile = std::unique_ptr<AudioFileSourcePROGMEM>(new AudioFileSourcePROGMEM(data, len));
        i2sRtttl = std::unique_ptr<AudioGeneratorRTTTL>(new AudioGeneratorRTTTL());
#ifdef AUDIO_RTTTL_SAMPLE_RATE
        i2sRtttl->SetRate(AUDIO_RTTTL_SAMPLE_RATE);
#endif
        if (i2sRtttl->begin(rtttlFile.get(), audioOut.get()))
            playLeadIn();
    }

    // Also handles actually playing the RTTTL, needs to be called in loop
    bool isPlaying()
    {
        if (i2sRtttl != nullptr && i2sRtttl->isRunning()) {
            if (i2sRtttl->loop())
                return true;
            // Drain queued DMA frames at natural end-of-song before stop() zeroes the buffer.
            audioOut->flush();
        }
        return false;
    }

    void stop()
    {
        if (i2sRtttl != nullptr) {
            i2sRtttl->stop();
            i2sRtttl = nullptr;
        }

        rtttlFile = nullptr;

        setCPUFast(false);
        ampEnable(false);
    }

    void readAloud(const char *text)
    {
        if (i2sRtttl != nullptr) {
            i2sRtttl->stop();
            i2sRtttl = nullptr;
        }

        ampEnable(true);
        if (audioOut->begin())
            playLeadIn();
        auto sam = std::unique_ptr<ESP8266SAM>(new ESP8266SAM);
        sam->Say(audioOut.get(), text);
        setCPUFast(false);
        audioOut->stop();
        ampEnable(false);
    }

  protected:
    int32_t runOnce() override
    {
        canSleep = true; // Assume we should not keep the board awake

        // if (i2sRtttl != nullptr && i2sRtttl->isRunning()) {
        //     i2sRtttl->loop();
        // }
        return AUDIO_THREAD_INTERVAL_MS;
    }

  private:
#ifdef ARCH_ESP32
    int preflight(void *deepSleep) { return (!deepSleep && i2sRtttl != nullptr && i2sRtttl->isRunning()) ? 1 : 0; }
    CallbackObserver<AudioThread, void *> preflightObserver{this, &AudioThread::preflight};
#endif

    static bool parseRtttlVolume(const char *rtttl, uint32_t len, uint32_t &volume)
    {
        for (uint32_t i = 0; i + 3 < len && rtttl[i] != ':'; ++i) {
            if (rtttl[i] != '~' || rtttl[i + 1] != 'v' || rtttl[i + 2] != '=')
                continue;

            uint32_t parsed = 0;
            uint32_t j = i + 3;
            while (j < len && rtttl[j] >= '0' && rtttl[j] <= '9') {
                parsed = parsed * 10 + static_cast<uint32_t>(rtttl[j++] - '0');
                if (parsed > 100)
                    parsed = 100;
            }
            if (j > i + 3) {
                volume = parsed;
                return true;
            }
            break;
        }
        return false;
    }

    static float rtttlGain(const void *data, uint32_t len)
    {
        const auto *rtttl = static_cast<const char *>(data);
        if (len >= 7 && std::strncmp(rtttl, "Silent:", 7) == 0)
            return 0.0f;

        uint32_t volume = 50;
        if (!parseRtttlVolume(rtttl, len, volume)) {
#if !MESHTASTIC_EXCLUDE_RTTTL && !MESHTASTIC_EXCLUDE_EXTERNALNOTIFICATION
            // System tones (e.g. boot chime) have no inline ~v=; inherit the saved ringtone volume.
            if (std::strncmp(rtttlConfig.ringtone, "Silent:", 7) == 0)
                return 0.0f;
            parseRtttlVolume(rtttlConfig.ringtone, strnlen(rtttlConfig.ringtone, sizeof(rtttlConfig.ringtone)), volume);
#endif
        }
        if (volume == 0)
            return 0.0f;

        // Perceptual curve; floor at 1/64 so low non-zero volumes don't quantize to 0 in AudioOutput::SetGain.
        const float norm = static_cast<float>(volume) / 100.0f;
        const float curved = AUDIO_MAX_RTTTL_GAIN * (0.15f * norm + 0.85f * norm * norm);
        return (curved < (1.0f / 64.0f)) ? (1.0f / 64.0f) : curved;
    }

    // Amps like the NS4150 need time to leave shutdown, longer when the enable is an I/O expander write.
    // Without a variant's AUDIO_AMP_SETTLE_MS the short system tones are over before any audio gets out.
    static void ampEnable(bool on)
    {
#ifdef AUDIO_AMP_ENABLE
        AUDIO_AMP_ENABLE(on);
#ifdef AUDIO_AMP_SETTLE_MS
        if (on)
            delay(AUDIO_AMP_SETTLE_MS);
#endif
#else
        (void)on;
#endif
    }

    // A codec that swallows its first frames after power-up defines AUDIO_TAKE_LEAD_IN_MS() (consume-once).
    void playLeadIn()
    {
#ifdef AUDIO_TAKE_LEAD_IN_MS
        const uint32_t leadInMs = AUDIO_TAKE_LEAD_IN_MS();
        if (!leadInMs)
            return;
        const uint32_t until = Time::timerEndsAtMillis(leadInMs);
        int16_t silence[2] = {0, 0};
        while (!Throttle::deadlinePassed(until)) {
            if (!audioOut->ConsumeSample(silence))
                delay(1);
        }
#endif
    }

    void initOutput()
    {
        audioOut = std::unique_ptr<AudioOutputI2S>(new AudioOutputI2S(1, AudioOutputI2S::EXTERNAL_I2S));
        audioOut->SetPinout(DAC_I2S_BCK, DAC_I2S_WS, DAC_I2S_DOUT, DAC_I2S_MCLK);
        audioOut->SetGain(AUDIO_OUTPUT_GAIN);
    };

    std::unique_ptr<AudioGeneratorRTTTL> i2sRtttl = nullptr;
    std::unique_ptr<AudioOutputI2S> audioOut = nullptr;

    std::unique_ptr<AudioFileSourcePROGMEM> rtttlFile = nullptr;
};

#endif

#pragma once

void c6l_init();
bool c6l_set_lna_en(bool enable);

// Keep external SGM13005L4 LNA enabled by default on both clean and update flashes unless explicitly changed.
#define DEFAULT_FEM_LNA_MODE meshtastic_Config_LoRaConfig_FEM_LNA_Mode_ENABLED

#define HAS_GPS 1
#define GPS_RX_PIN 4
#define GPS_TX_PIN 5
#define GPS_BAUDRATE 115200
// Grove UART accepts interchangeable AT6668 (115200) and MAX-M10S (9600/38400); allow baud sweep.
#define GPS_BAUDRATE_FIXED 0

#define I2C_SDA 10
#define I2C_SCL 8

#define PIN_BUZZER 11

#define HAS_NEOPIXEL                         // Enable the use of neopixels
#define NEOPIXEL_COUNT 1                     // How many neopixels are connected
#define NEOPIXEL_DATA 2                      // gpio pin used to send data to the neopixels
#define NEOPIXEL_TYPE (NEO_GRB + NEO_KHZ800) // type of neopixels in use
#define ENABLE_AMBIENTLIGHTING               // Turn on Ambient Lighting

#define OLED_COMPACT_UI

// #define BUTTON_PIN 9
#define BUTTON_EXTENDER

#undef LORA_SCK
#undef LORA_MISO
#undef LORA_MOSI
#undef LORA_CS

// WaveShare Core1262-868M OK
// https://www.waveshare.com/wiki/Core1262-868M
#define USE_SX1262

#define LORA_MISO 22
#define LORA_SCK 20
#define LORA_MOSI 21
#define LORA_CS 23
#define LORA_RESET RADIOLIB_NC
#define LORA_DIO1 7
#define LORA_BUSY 19
#define SX126X_CS LORA_CS
#define SX126X_DIO1 LORA_DIO1
#define SX126X_BUSY LORA_BUSY
#define SX126X_RESET LORA_RESET
#define SX126X_DIO2_AS_RF_SWITCH
#define SX126X_DIO3_TCXO_VOLTAGE 3.0

// JP Giteki limits (MIC 211-250603, ATC Report 2504U29565E-RF-07C: 922.0-923.4 MHz, 125/500 kHz; 5.0mW->6dBm, 1.5mW->1dBm)
#define JP_GITEKI_FREQ_MIN_MHZ 921.9f
#define JP_GITEKI_FREQ_MAX_MHZ 923.5f
#define JP_GITEKI_ALLOWED_BW_MASK 0x0Au // 125 kHz (bit 1) | 500 kHz (bit 3)
#define JP_GITEKI_MAX_BONDED_UNITS 3u
#define JP_GITEKI_ALLOWED_UNIT_MASK 0x05u // 1 unit (bit 0) | 3 units (bit 2)
#define JP_GITEKI_MAX_TX_POWER_DBM 6
#define JP_GITEKI_MAX_TX_POWER_1UNIT_DBM 6
#define JP_GITEKI_MAX_TX_POWER_3UNIT_DBM 1

#define USE_SPISSD1306
#define DISPLAY_FORCE_SMALL_FONTS
#define SSD1306_NSS 6 // CS
#define SSD1306_RS 18 // DC
#define SSD1306_RESET 15
// #define OLED_DG 1
// Tiny OLED panel - opts into compile-time layout/font/feature substitutions
// gated on OLED_TINY across the graphics stack.
#define OLED_TINY
#define SCREEN_TRANSITION_FRAMERATE 10
#define BRIGHTNESS_DEFAULT 130 // Medium Low Brightness

#define SERIAL_PRINT_PORT 1

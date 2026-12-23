/*
Wio-E5 mini (formerly LoRa-E5 mini)
https://www.seeedstudio.com/LoRa-E5-mini-STM32WLE5JC-p-4869.html
https://www.seeedstudio.com/LoRa-E5-Wireless-Module-p-4745.html
*/

/*
This variant is a work in progress.
Do not expect a working Meshtastic device with this target.
*/

#ifndef _VARIANT_WIOE5_
#define _VARIANT_WIOE5_

#define USE_STM32WLx

#define LED_POWER PB5
#define LED_STATE_ON 0

#define WIO_E5

// LoRa
// https://github.com/Seeed-Studio/LoRaWan-E5-Node/blob/163c05379b1805dd8f2c061d4557a69985acc953/Middlewares/Third_Party/SubGHz_Phy/stm32_radio_driver/radio_driver.c#L94
#define SX126X_DIO3_TCXO_VOLTAGE 1.7

#define HAS_LSE 1
#define STM32WL_LSE_DRIVE RCC_LSEDRIVE_LOW

#define HAS_SENSOR 1

#define HAS_GPS 1
#define GPS_TX_PIN PC1
#define GPS_RX_PIN PC0

// JP Giteki limits (Seeed LoRa-E5-HF, MIC 201-230184: n=1 <= 125 kHz in 920.5-923.5 MHz, 16.00mW->12dBm)
#define JP_GITEKI_FREQ_MIN_MHZ 920.5f
#define JP_GITEKI_FREQ_MAX_MHZ 923.5f
#define JP_GITEKI_BW_MAX_KHZ 125.0f
#define JP_GITEKI_MAX_BONDED_UNITS 1u
#define JP_GITEKI_MAX_TX_POWER_DBM 12

#endif

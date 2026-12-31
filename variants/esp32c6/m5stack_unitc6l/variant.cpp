#include "configuration.h"
#include "driver/gpio.h"
#include <Arduino.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
// I2C device addr
#define PI4IO_M_ADDR 0x43

// PI4IO registers
#define PI4IO_REG_CHIP_RESET 0x01
#define PI4IO_REG_IO_DIR 0x03
#define PI4IO_REG_OUT_SET 0x05
#define PI4IO_REG_OUT_H_IM 0x07
#define PI4IO_REG_IN_DEF_STA 0x09
#define PI4IO_REG_PULL_EN 0x0B
#define PI4IO_REG_PULL_SEL 0x0D
#define PI4IO_REG_IN_STA 0x0F
#define PI4IO_REG_INT_MASK 0x11
#define PI4IO_REG_IRQ_STA 0x13
// PI4IO

#define setbit(x, y) x |= (0x01 << y)
#define clrbit(x, y) x &= ~(0x01 << y)
#define reversebit(x, y) x ^= (0x01 << y)
#define getbit(x, y) ((x) >> (y) & 0x01)

static SemaphoreHandle_t pi4ioWireMutex = nullptr;
static uint8_t pi4ioOutSetShadow = 0b11100000;
static bool pi4ioInitialized = false;

static SemaphoreHandle_t ensurePi4ioMutex()
{
    if (!pi4ioWireMutex) {
        pi4ioWireMutex = xSemaphoreCreateMutex();
    }
    return pi4ioWireMutex;
}

static bool pi4ioReadByte(uint8_t addr, uint8_t reg, uint8_t *value)
{
    SemaphoreHandle_t mtx = ensurePi4ioMutex();
    if (mtx) {
        xSemaphoreTake(mtx, portMAX_DELAY);
    }
    Wire.beginTransmission(addr);
    Wire.write(reg);
    const uint8_t txErr = Wire.endTransmission();
    bool ok = false;
    if (txErr == 0 && Wire.requestFrom(addr, (uint8_t)1) == 1 && Wire.available()) {
        *value = Wire.read();
        ok = true;
    }
    if (mtx) {
        xSemaphoreGive(mtx);
    }
    return ok;
}

bool i2c_read_byte(uint8_t addr, uint8_t reg, uint8_t *value)
{
    return pi4ioReadByte(addr, reg, value);
}

/*******************************************************************/
static bool pi4ioWriteByte(uint8_t addr, uint8_t reg, uint8_t value)
{
    SemaphoreHandle_t mtx = ensurePi4ioMutex();
    if (mtx) {
        xSemaphoreTake(mtx, portMAX_DELAY);
    }
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(value);
    const uint8_t err = Wire.endTransmission();
    if (mtx) {
        xSemaphoreGive(mtx);
    }
    return err == 0;
}

bool i2c_write_byte(uint8_t addr, uint8_t reg, uint8_t value)
{
    return pi4ioWriteByte(addr, reg, value);
}

bool c6l_set_lna_en(bool enable)
{
    SemaphoreHandle_t mtx = ensurePi4ioMutex();
    if (mtx) {
        xSemaphoreTake(mtx, portMAX_DELAY);
    }
    uint8_t nextOut = pi4ioOutSetShadow;
    if (enable) {
        setbit(nextOut, 5);
    } else {
        clrbit(nextOut, 5);
    }
    if (pi4ioInitialized && nextOut == pi4ioOutSetShadow) {
        if (mtx) {
            xSemaphoreGive(mtx);
        }
        return true;
    }
    uint8_t err = 4;
    for (int attempt = 0; attempt < 2; ++attempt) {
        if (attempt > 0)
            delayMicroseconds(100);
        Wire.beginTransmission(PI4IO_M_ADDR);
        Wire.write(PI4IO_REG_OUT_SET);
        Wire.write(nextOut);
        err = Wire.endTransmission();
        if (err == 0) {
            pi4ioOutSetShadow = nextOut;
            break;
        }
    }
    if (mtx) {
        xSemaphoreGive(mtx);
    }
    if (err != 0) {
        LOG_WARN("C6L PI4IO LNA_EN=%d write failed (err=%u)", enable ? 1 : 0, err);
        return false;
    }
    return true;
}

/*******************************************************************/
void c6l_init()
{
    ensurePi4ioMutex();
    // P7 LoRa Reset
    // P6 RF Switch
    // P5 LNA Enable

    pi4ioInitialized = false;
    printf("pi4io_init\n");
    uint8_t in_data = 0;
    i2c_write_byte(PI4IO_M_ADDR, PI4IO_REG_CHIP_RESET, 0xFF);
    vTaskDelay(10 / portTICK_PERIOD_MS);
    i2c_read_byte(PI4IO_M_ADDR, PI4IO_REG_CHIP_RESET, &in_data);
    vTaskDelay(10 / portTICK_PERIOD_MS);
    bool ok = pi4ioWriteByte(PI4IO_M_ADDR, PI4IO_REG_IO_DIR, 0b11100000); // P5,P6,P7 as outputs
    vTaskDelay(10 / portTICK_PERIOD_MS);
    i2c_write_byte(PI4IO_M_ADDR, PI4IO_REG_OUT_H_IM, 0b00011100); // High-Impedance
    vTaskDelay(10 / portTICK_PERIOD_MS);
    i2c_write_byte(PI4IO_M_ADDR, PI4IO_REG_PULL_SEL, 0b11100011); // pull up/down select, 0 down, 1 up
    vTaskDelay(10 / portTICK_PERIOD_MS);
    i2c_write_byte(PI4IO_M_ADDR, PI4IO_REG_PULL_EN, 0b11100011); // pull up/down enable, 0 disable, 1 enable
    vTaskDelay(10 / portTICK_PERIOD_MS);
    i2c_write_byte(PI4IO_M_ADDR, PI4IO_REG_IN_DEF_STA,
                   0b00000011); // P0 P1 default to high level; button press triggers the interrupt
    vTaskDelay(10 / portTICK_PERIOD_MS);
    i2c_write_byte(PI4IO_M_ADDR, PI4IO_REG_INT_MASK, 0b11111100); // P0 P1 interrupts enabled (0 = enable, 1 = disable)
    vTaskDelay(10 / portTICK_PERIOD_MS);
    ok = pi4ioWriteByte(PI4IO_M_ADDR, PI4IO_REG_OUT_SET, 0b10000000) && ok; // default output is 0
    vTaskDelay(10 / portTICK_PERIOD_MS);
    i2c_read_byte(PI4IO_M_ADDR, PI4IO_REG_IRQ_STA, &in_data); // read IRQ_STA to clear the flag
    vTaskDelay(10 / portTICK_PERIOD_MS);

    ok = pi4ioReadByte(PI4IO_M_ADDR, PI4IO_REG_OUT_SET, &in_data) && ok;
    if (ok) {
        setbit(in_data, 6); // enable SX_ANT_SW
        setbit(in_data, 5); // enable SX_LNA_EN
        ok = pi4ioWriteByte(PI4IO_M_ADDR, PI4IO_REG_OUT_SET, in_data);
    }
    if (ok) {
        pi4ioOutSetShadow = in_data;
        pi4ioInitialized = true;
    } else {
        LOG_WARN("C6L PI4IO init I2C failed; shadow uninitialized");
    }
}

#include "baro_ms5611.h"
#include <Arduino.h>

// Standard MS5611 addresses
static const uint8_t MS5611_ADDR_1 = 0x77;
static const uint8_t MS5611_ADDR_2 = 0x76;

bool MS5611::detect()
{
    uint8_t addresses[] = {MS5611_ADDR_1, MS5611_ADDR_2};
    for (uint8_t addr : addresses)
    {
        m_address = addr;

        // Attempt to reset
        writeRegister(CMD_RESET, nullptr, 0);
        delay(3);

        // Attempt to read PROM 0 to see if device is responding
        // We use a canary value to detect if readRegister actually read something
        uint8_t data[2] = {0xAA, 0x55};
        readRegister(CMD_READ_PROM, data, 2);

        // If data is unchanged, it means the device didn't respond
        if (data[0] == 0xAA && data[1] == 0x55)
            continue;

        return true;
    }
    return false;
}

void MS5611::initialize()
{
    if (m_initialized)
        return;

    // Reset device
    writeRegister(CMD_RESET, nullptr, 0);
    delay(4);

    // Read calibration coefficients C1-C6
    for (uint8_t i = 1; i <= 6; i++)
    {
        C[i] = readProm(i);
    }

    m_initialized = true;
}

uint16_t MS5611::readProm(uint8_t reg)
{
    uint8_t data[2];
    readRegister(CMD_READ_PROM + (reg * 2), data, 2);
    return (uint16_t)data[0] << 8 | data[1];
}

uint8_t MS5611::getTemperatureDuration()
{
    // OSR = 4096 (0x08) -> ~9ms
    return 10;
}

void MS5611::startTemperature()
{
    // Start D2 conversion
    writeRegister(CMD_CONVERT_D2 + OSR, nullptr, 0);
}

int32_t MS5611::getTemperature()
{
    D2 = readADC();
    if (D2 == 0)
        return TEMPERATURE_INVALID;

    // Temp calculation
    // dT = D2 - TREF = D2 - C5 * 2^8
    dT = (int64_t)D2 - ((int64_t)C[5] << 8);

    // TEMP = 2000 + dT * TEMPSENS = 2000 + dT * C6 / 2^23
    int64_t temp64 = 2000 + (dT * (int64_t)C[6] >> 23);

    // 2nd order compensation
    if (temp64 < 2000)
    {
        int64_t T2 = (dT * dT) >> 31;
        temp64 -= T2;
    }

    TEMP = (int32_t)temp64;
    return TEMP; // Centi-degrees
}

uint8_t MS5611::getPressureDuration()
{
    // OSR = 4096 (0x08) -> ~9ms
    return 10;
}

void MS5611::startPressure()
{
    // Start D1 conversion
    writeRegister(CMD_CONVERT_D1 + OSR, nullptr, 0);
}

uint32_t MS5611::getPressure()
{
    uint32_t D1 = readADC();
    if (D1 == 0)
        return PRESSURE_INVALID;

    // Pressure calculation
    // OFF = OFF_T1 + TCO * dT = C2 * 2^16 + (C4 * dT) / 2^7
    int64_t OFF = ((int64_t)C[2] << 16) + (((int64_t)C[4] * dT) >> 7);

    // SENS = SENS_T1 + TCS * dT = C1 * 2^15 + (C3 * dT) / 2^8
    int64_t SENS = ((int64_t)C[1] << 15) + (((int64_t)C[3] * dT) >> 8);

    // 2nd order compensation
    if (TEMP < 2000)
    {
        // Low temp
        int64_t t2 = (int64_t)(TEMP - 2000) * (TEMP - 2000);
        int64_t OFF2 = 5 * t2 >> 1;  // 2.5 * t^2
        int64_t SENS2 = 5 * t2 >> 2; // 1.25 * t^2

        if (TEMP < -1500)
        {
            // Very low temp
            int64_t t3 = (int64_t)(TEMP + 1500) * (TEMP + 1500);
            OFF2 += 7 * t3;
            SENS2 += 11 * t3 >> 1;
        }

        OFF -= OFF2;
        SENS -= SENS2;
    }

    // P = (D1 * SENS / 2^21 - OFF) / 2^15
    int64_t P = (((D1 * SENS) >> 21) - OFF) >> 15;

    return (uint32_t)P; // Pa
}

uint32_t MS5611::readADC()
{
    uint8_t buf[3];
    readRegister(CMD_READ_ADC, buf, 3);

    uint32_t val = (uint32_t)buf[0] << 16;
    val |= (uint32_t)buf[1] << 8;
    val |= buf[2];
    return val;
}

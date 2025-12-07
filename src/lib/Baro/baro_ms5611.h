#pragma once

#include "baro_base.h"

class MS5611 : public BaroI2CBase
{
public:
    MS5611() : BaroI2CBase() {}

    // Detect if chip is present
    static bool detect();

    // BaroBase methods
    void initialize() override;
    uint8_t getTemperatureDuration() override;
    void startTemperature() override;
    int32_t getTemperature() override;

    uint8_t getPressureDuration() override;
    void startPressure() override;
    uint32_t getPressure() override;

protected:
    // Commands
    static const uint8_t CMD_RESET = 0x1E;
    static const uint8_t CMD_CONVERT_D1 = 0x40; // Pressure
    static const uint8_t CMD_CONVERT_D2 = 0x50; // Temperature
    static const uint8_t CMD_READ_ADC = 0x00;
    static const uint8_t CMD_READ_PROM = 0xA0;

    // Oversampling settings (OSR) - using OSR_ULTRA_LOW (256) as default from example?
    // Actually the example says default OSR_ULTRA_LOW, but let's check what resolution we want.
    // ExpressLRS usually wants efficiency, but baro needs precision for vario.
    // Let's use OSR=4096 (Highest precision) closely referenced in other drivers or similar.
    // The example uses:
    // OSR_ULTRA_HIGH = 12 (4096)
    // OSR_HIGH       = 11 (2048)
    // OSR_STANDARD   = 10 (1024)
    // OSR_LOW        = 9  (512)
    // OSR_ULTRA_LOW  = 8  (256)
    // The command is CMD_CONVERT_D1 + 2 * OSR_index.
    // If we want OSR=4096, index is 12 -> offset 8? Wait.
    // Example: convert(MS5611_CMD_CONVERT_D1, bits).
    // bits 8..12.
    // index = bits. index -= 8. offset = index * 2.
    // so 4096 (12) -> index 4 -> offset 8.
    // CMD = 0x40 + 8 = 0x48.

    // Let's define the specific command values for OSR=4096 (max precision)
    // typical for cleanflight/experimental drivers.
    // OSR 4096 -> 9.04 ms conversion time typical.
    static const uint8_t OSR = 0x08; // 4096

    uint16_t C[7]; // Calibration coefficients
    int64_t dT;    // Difference between actual and reference temperature
    int32_t TEMP;  // Actual temperature (-40...85C with 0.01 resolution)

    // For temperature compensation of pressure
    // We need to store D2 (temperature raw) to calculate dT for Pressure calculation
    uint32_t D2; 

    // Helper to read 16-bit PROM value
    uint16_t readProm(uint8_t reg);
    // Helper to read 24-bit ADC value
    uint32_t readADC();
};

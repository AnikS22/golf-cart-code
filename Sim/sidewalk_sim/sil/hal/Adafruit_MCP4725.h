// Host stand-in for Adafruit_MCP4725 — SIL builds only. Records the 12-bit code
// written to each I2C address so the sim can turn it into a throttle-pin voltage.
#pragma once
#include <stdint.h>
#include "Wire.h"

void sil_dac_write(uint8_t addr, uint16_t code);

class Adafruit_MCP4725 {
public:
    bool begin(uint8_t addr = 0x62, TwoWire* = &Wire) { addr_ = addr; return true; }
    bool setVoltage(uint16_t output, bool /*writeEEPROM*/, uint32_t /*i2c_hz*/ = 400000) {
        sil_dac_write(addr_, output > 4095 ? 4095 : output);
        return true;
    }
private:
    uint8_t addr_ = 0x62;
};

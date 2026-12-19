// Host stand-in for the Teensy Wire (I2C) library — SIL builds only.
#pragma once
#include <stdint.h>

class TwoWire {
public:
    void begin() {}
    void setClock(uint32_t) {}
};
extern TwoWire Wire;

// Host (macOS/Linux) stand-in for the Teensy 4.1 Arduino core — SIL builds only.
//
// Lets Software/firmware/*/src/main.cpp compile UNMODIFIED into a shared library
// that the Python system sim drives. Time, pins, CAN, I2C DACs and the USB
// serial console are all virtual and owned by sil_hal.cpp; the sim advances the
// clock, sets input pins, and routes CAN frames between the firmware images.
//
// Only what the GEM firmwares use is implemented. If a firmware change needs
// more of the Arduino API, add it here (keep semantics identical to Teensyduino).
#pragma once

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdio.h>

typedef bool boolean;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define INPUT_PULLDOWN 3

#define DEC 10
#define HEX 16
#define BIN 2

// Teensy 4.1 analog pin numbers
#define A0 14
#define A1 15
#define A2 16
#define A3 17

#define F(s) (s)

uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
int digitalRead(uint8_t pin);
int analogRead(uint8_t pin);
void analogReadResolution(unsigned bits);

class SilSerial {
public:
    void begin(unsigned long) {}
    operator bool() const { return true; }
    int available();
    int read();
    void print(const char* s);
    void print(char c);
    void print(int v, int base = DEC);
    void print(unsigned int v, int base = DEC);
    void print(long v, int base = DEC);
    void print(unsigned long v, int base = DEC);
    void print(double v, int digits = 2);
    void println();
    template <typename T> void println(T v) { print(v); println(); }
    template <typename T> void println(T v, int arg) { print(v, arg); println(); }
};
extern SilSerial Serial;

class IntervalTimer {
public:
    bool begin(void (*fn)(), uint32_t period_us);
    void priority(uint8_t) {}
    void end();
private:
    int slot_ = -1;
};

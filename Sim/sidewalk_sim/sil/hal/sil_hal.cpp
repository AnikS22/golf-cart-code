// Virtual Teensy 4.1 for software-in-the-loop runs of the GEM firmwares.
//
// One copy of this file is linked into EACH firmware shared library, so every
// firmware image has its own clock, pins, CAN queues and console (they're as
// isolated as two physical Teensies). The Python side (gemsys/teensy_sil.py)
// drives it through the extern "C" API at the bottom.
#include "Arduino.h"
#include "FlexCAN_T4.h"
#include "Wire.h"
#include "Adafruit_MCP4725.h"

#include <deque>
#include <string>

void setup();
void loop();

namespace {
uint64_t g_us = 0;                // virtual time since power-on
int g_pin_mode[64];
int g_pin_out[64];                // what the firmware drove (OUTPUT pins)
int g_pin_in[64];                 // what the outside world drives (INPUT pins)
int g_analog[64];                 // raw counts at the configured resolution
unsigned g_adc_bits = 10;
uint16_t g_dac[128];              // MCP4725 code by I2C address

std::deque<CAN_message_t> g_rx[4];   // sim -> firmware
std::deque<CAN_message_t> g_tx[4];   // firmware -> sim
_MB_ptr g_cb[4] = {nullptr, nullptr, nullptr, nullptr};

std::string g_out;                // console output not yet collected
std::deque<char> g_in;            // console input

struct Timer { void (*fn)(); uint32_t period; uint64_t next; bool on; };
Timer g_timers[4];

struct Init {
    Init() {
        for (int i = 0; i < 64; i++) { g_pin_mode[i] = INPUT; g_pin_out[i] = 0; g_pin_in[i] = 0; g_analog[i] = 0; }
        for (int i = 0; i < 128; i++) g_dac[i] = 0;
        for (auto& t : g_timers) t = Timer{nullptr, 0, 0, false};
    }
} g_init;
}  // namespace

SilSerial Serial;
TwoWire Wire;

// ── Arduino core ────────────────────────────────────────────────────────────
uint32_t millis() { return (uint32_t)(g_us / 1000); }
uint32_t micros() { return (uint32_t)g_us; }
void delay(uint32_t) {}
void delayMicroseconds(uint32_t) {}
void pinMode(uint8_t pin, uint8_t mode) { if (pin < 64) g_pin_mode[pin] = mode; }
void digitalWrite(uint8_t pin, uint8_t val) { if (pin < 64) g_pin_out[pin] = val ? 1 : 0; }
int digitalRead(uint8_t pin) {
    if (pin >= 64) return 0;
    return g_pin_mode[pin] == OUTPUT ? g_pin_out[pin] : g_pin_in[pin];
}
int analogRead(uint8_t pin) { return pin < 64 ? g_analog[pin] : 0; }
void analogReadResolution(unsigned bits) { g_adc_bits = bits; }

int SilSerial::available() { return (int)g_in.size(); }
int SilSerial::read() {
    if (g_in.empty()) return -1;
    char c = g_in.front(); g_in.pop_front(); return (unsigned char)c;
}
static void out(const char* s) { if (g_out.size() < (1u << 20)) g_out += s; }
void SilSerial::print(const char* s) { out(s); }
void SilSerial::print(char c) { char b[2] = {c, 0}; out(b); }
void SilSerial::print(long v, int base) {
    char b[40];
    if (base == HEX) snprintf(b, sizeof b, "%lX", (unsigned long)v); else snprintf(b, sizeof b, "%ld", v);
    out(b);
}
void SilSerial::print(unsigned long v, int base) {
    char b[40];
    snprintf(b, sizeof b, base == HEX ? "%lX" : "%lu", v);
    out(b);
}
void SilSerial::print(int v, int base) { print((long)v, base); }
void SilSerial::print(unsigned int v, int base) { print((unsigned long)v, base); }
void SilSerial::print(double v, int digits) { char b[64]; snprintf(b, sizeof b, "%.*f", digits, v); out(b); }
void SilSerial::println() { out("\r\n"); }

bool IntervalTimer::begin(void (*fn)(), uint32_t period_us) {
    for (int i = 0; i < 4; i++) {
        if (!g_timers[i].on) {
            g_timers[i] = Timer{fn, period_us, g_us + period_us, true};
            slot_ = i;
            return true;
        }
    }
    return false;
}
void IntervalTimer::end() { if (slot_ >= 0) g_timers[slot_].on = false; slot_ = -1; }

// ── CAN ─────────────────────────────────────────────────────────────────────
void sil_can_register(int bus, _MB_ptr cb) { if (bus >= 0 && bus < 4) g_cb[bus] = cb; }
int sil_can_firmware_write(int bus, const CAN_message_t& msg) {
    if (bus < 0 || bus >= 4) return 0;
    if (g_tx[bus].size() > 4096) return 0;   // bus off / nobody listening
    g_tx[bus].push_back(msg);
    return 1;
}
int sil_can_events(int bus) {
    int n = 0;
    while (!g_rx[bus].empty()) {
        CAN_message_t m = g_rx[bus].front();
        g_rx[bus].pop_front();
        if (g_cb[bus]) g_cb[bus](m);
        n++;
    }
    return n;
}

void sil_dac_write(uint8_t addr, uint16_t code) { if (addr < 128) g_dac[addr] = code; }

// ── API for the Python sim ──────────────────────────────────────────────────
extern "C" {
void sil_boot() { setup(); }

// Advance virtual time by `ms`, firing IntervalTimers on schedule and calling
// loop() once per millisecond (the real loop spins far faster; every periodic
// task in the GEM firmwares is >= 5 ms, so 1 kHz loop() is faithful for them).
void sil_run_ms(uint32_t ms) {
    for (uint32_t k = 0; k < ms; k++) {
        uint64_t end = g_us + 1000;
        for (;;) {
            uint64_t next = end;
            int who = -1;
            for (int i = 0; i < 4; i++)
                if (g_timers[i].on && g_timers[i].next <= next) { next = g_timers[i].next; who = i; }
            if (who < 0) break;
            g_us = next;
            g_timers[who].next += g_timers[who].period;
            g_timers[who].fn();
        }
        g_us = end;
        loop();
    }
}

uint32_t sil_millis() { return millis(); }
void sil_set_pin(int pin, int val) { if (pin >= 0 && pin < 64) g_pin_in[pin] = val ? 1 : 0; }
int sil_get_pin(int pin) { return (pin >= 0 && pin < 64) ? g_pin_out[pin] : 0; }
int sil_get_pin_mode(int pin) { return (pin >= 0 && pin < 64) ? g_pin_mode[pin] : -1; }
void sil_set_analog(int pin, int counts) { if (pin >= 0 && pin < 64) g_analog[pin] = counts; }
unsigned sil_adc_bits() { return g_adc_bits; }
int sil_dac_code(int addr) { return (addr >= 0 && addr < 128) ? g_dac[addr] : -1; }

void sil_can_inject(int bus, uint32_t id, int ext, int len, const uint8_t* data) {
    if (bus < 0 || bus >= 4) return;
    CAN_message_t m{};
    m.id = id;
    m.flags.extended = ext != 0;
    m.len = (uint8_t)(len > 8 ? 8 : len);
    memcpy(m.buf, data, m.len);
    m.bus = (uint8_t)bus;
    m.timestamp = (uint16_t)(g_us & 0xFFFF);
    if (g_rx[bus].size() < 256) g_rx[bus].push_back(m);   // RX_SIZE_256 overflow drops
}

// Pops the oldest frame the firmware transmitted on `bus`. Returns 0 if none.
int sil_can_take(int bus, uint32_t* id, int* ext, int* len, uint8_t* data) {
    if (bus < 0 || bus >= 4 || g_tx[bus].empty()) return 0;
    CAN_message_t m = g_tx[bus].front();
    g_tx[bus].pop_front();
    *id = m.id; *ext = m.flags.extended; *len = m.len;
    memcpy(data, m.buf, 8);
    return 1;
}

int sil_serial_take(char* buf, int n) {
    int k = (int)g_out.size() < n - 1 ? (int)g_out.size() : n - 1;
    memcpy(buf, g_out.data(), k);
    buf[k] = 0;
    g_out.erase(0, k);
    return k;
}
void sil_serial_feed(const char* s) { while (*s) g_in.push_back(*s++); }
}

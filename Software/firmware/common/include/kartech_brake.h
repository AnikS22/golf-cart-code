/*
 * kartech_brake.h — J1939 driver for the Kar-Tech 1A001HAJ linear actuator (brake).
 *
 * Header-only, templated on the FlexCAN_T4 bus type:
 *
 *     FlexCAN_T4<CAN3, RX_SIZE_256, TX_SIZE_16> kartech_can;
 *     kartech::Actuator brake;
 *     ...every 20 ms:  brake.update(kartech_can, millis(), permil, engage);
 *
 * PROTOCOL — the one PROVEN ON THE BENCH 2026-07-17 (brake_test_teensy, Kar-Tech
 * datasheet 1A001HAJ rev 1.30, docs/internal/reference_kartech_brake.md):
 *   - 250 kbps, 29-bit extended IDs, dedicated bus (never the GEM J1939 bus).
 *   - Command ID 0x00FF0000 (priority 0). Report ID 0x00FF0001.
 *     The actuator FILTERS PRIORITY: 0x18FF0000 is ignored, and so was the
 *     0x00FF0080 this header used to send (source address 0x80 from the 2020
 *     notes). Found by the SIL harness: the old ID never moved the actuator.
 *   - Position command: {0x0F, 0x4A, DPOS_LO, CE|ME|DPOS_HI(5 bits), 0,0,0,0}
 *       counts = inches*1000 + 500, working range 550..3450 (outside = ignored)
 *       byte3 bit7 = clutch enable, bit6 = motor enable
 *       0x4A = data type 0x0A + auto-reply (actuator answers with the
 *       Enhanced Position Report, byte0 = 152, on the report ID)
 *   - Clutch sequencing (datasheet, clutch life): clutch ON >= 20 ms before
 *     motor ON; motor OFF >= 20 ms before clutch OFF.
 *   - Actuator failsafe: no command for 1 s -> clutch + motor off (shaft free).
 *
 * The 2020 BrakeDuino "magic" frames decode under this formula (e.g. 196,137 =
 * clutch on / motor off at 2500 counts = 2.0"); they're kept below for the
 * Pedals serial bench UI, now on the correct ID.
 *
 * BRAKE TRAVEL — PLACEHOLDERS until the linkage kit (1A0018A) is installed:
 *   POS_RELEASE = actuator position where the pedal is untouched
 *   POS_FULL    = actuator position for full service braking
 *   Measure both on the cart with the clutch engaged and update here AND in
 *   the SIL plant (Sim/sidewalk_sim/gemsys/plant.py, KartechActuator).
 */

#ifndef KARTECH_BRAKE_H
#define KARTECH_BRAKE_H

#include <stdint.h>
#include <FlexCAN_T4.h>

namespace kartech {

constexpr uint32_t TX_ID         = 0x00FF0000U;  /* command, priority 0 (bench-proven) */
constexpr uint32_t REPORT_ID     = 0x00FF0001U;  /* Enhanced Position Report etc. */
constexpr uint8_t  HEADER_BYTE_0 = 0x0F;          /* position command */
constexpr uint8_t  HEADER_BYTE_1 = 0x4A;          /* data type 0x0A + auto-reply */

constexpr uint16_t POS_MIN       = 550;           /* 0.05" datasheet working min */
constexpr uint16_t POS_MAX       = 3450;          /* 2.95" datasheet working max */
constexpr uint16_t POS_RELEASE   = 600;           /* PLACEHOLDER: pedal untouched (0.10") */
constexpr uint16_t POS_FULL      = 2500;          /* PLACEHOLDER: full brake (2.00") */
constexpr uint32_t CLUTCH_LEAD_MS = 25;           /* >= 20 ms per datasheet */

template <typename Bus>
inline void send_raw(Bus& bus, uint8_t b2, uint8_t b3) {
    CAN_message_t f{};
    f.id              = TX_ID;
    f.flags.extended  = 1;
    f.len             = 8;
    f.buf[0] = HEADER_BYTE_0;
    f.buf[1] = HEADER_BYTE_1;
    f.buf[2] = b2;
    f.buf[3] = b3;
    bus.write(f);
}

template <typename Bus>
inline void send_position(Bus& bus, uint16_t counts, bool clutch, bool motor) {
    if (counts < POS_MIN) counts = POS_MIN;
    if (counts > POS_MAX) counts = POS_MAX;
    const uint8_t lo = (uint8_t)(counts & 0xFFu);
    const uint8_t hi = (uint8_t)(((counts >> 8) & 0x1Fu) | (clutch ? 0x80u : 0u) | (motor ? 0x40u : 0u));
    send_raw(bus, lo, hi);
}

inline uint16_t permil_to_counts(uint16_t brake_permil) {
    if (brake_permil > 1000u) brake_permil = 1000u;
    return (uint16_t)((int32_t)POS_RELEASE +
                      ((int32_t)POS_FULL - (int32_t)POS_RELEASE) * (int32_t)brake_permil / 1000);
}

/* Stateful driver: enforces clutch/motor sequencing. Call at 50 Hz.
 *   engage=true  -> clutch on, then motor on, hold position for brake_permil
 *   engage=false -> drive to POS_RELEASE, motor off, then clutch off (shaft free
 *                   so the driver's own foot works normally) */
struct Actuator {
    bool     clutch = false;
    bool     motor  = false;
    uint32_t stage_ms = 0;
    uint32_t release_since_ms = 0;
    uint16_t last_counts = POS_RELEASE;

    template <typename Bus>
    void update(Bus& bus, uint32_t now, uint16_t brake_permil, bool engage) {
        if (engage) {
            release_since_ms = 0;
            if (!clutch) { clutch = true; stage_ms = now; }
            else if (!motor && now - stage_ms >= CLUTCH_LEAD_MS) { motor = true; stage_ms = now; }
            last_counts = permil_to_counts(brake_permil);
        } else {
            last_counts = POS_RELEASE;
            if (motor || clutch) {
                if (release_since_ms == 0) release_since_ms = now ? now : 1;
                // give the motor 400 ms to back the rod off the pedal first
                if (motor && now - release_since_ms >= 400) { motor = false; stage_ms = now; }
                else if (!motor && clutch && now - stage_ms >= CLUTCH_LEAD_MS) { clutch = false; }
            }
        }
        send_position(bus, last_counts, clutch, motor);
    }
};

/* 2020-team frames (decoded: see header comment), for the bench serial UI. */
template <typename Bus> inline void clutch_on(Bus& b)        { send_raw(b, 196, 137); }  /* clutch, 2.0" */
template <typename Bus> inline void clutch_off(Bus& b)       { send_raw(b, 208,   7); }
template <typename Bus> inline void extend_3in(Bus& b)       { send_raw(b,  91, 204); }
template <typename Bus> inline void retract(Bus& b)          { send_raw(b, 238, 195); }
template <typename Bus> inline void brake_full(Bus& b)       { send_raw(b, 193, 203); }
template <typename Bus> inline void brake_light(Bus& b)      { send_raw(b, 105, 204); }
template <typename Bus> inline void release_to_stock(Bus& b) { send_raw(b, 192, 205); }

/* Raw position with clutch+motor on (bench UI `pos NNNN`). */
template <typename Bus>
inline void send_position_14bit(Bus& bus, uint16_t counts) { send_position(bus, counts, true, true); }

/* 2020 RPi-serial API: demand byte 0..255 -> 0..1000 permil of brake travel. */
template <typename Bus>
inline void send_demand_byte(Bus& bus, uint8_t demand_0_255) {
    send_position(bus, permil_to_counts((uint16_t)(demand_0_255 * 1000u / 255u)), true, true);
}

/* Stateless proportional command (no sequencing) — bench use only. */
template <typename Bus>
inline void send_brake_permil(Bus& bus, uint16_t brake_permil) {
    send_position(bus, permil_to_counts(brake_permil), true, true);
}

}  /* namespace kartech */

#endif /* KARTECH_BRAKE_H */

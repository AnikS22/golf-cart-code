// Host stand-in for tonton81/FlexCAN_T4 — SIL builds only.
// Each FlexCAN_T4<CANx> instance maps to virtual bus index x. Frames written by
// the firmware queue in sil_hal.cpp for the sim to route; frames the sim injects
// are delivered to the onReceive() callback from inside events(), exactly where
// the real library's FIFO-interrupt path would call it.
#pragma once
#include <stdint.h>

enum CAN_DEV_TABLE { CAN0 = 0, CAN1 = 1, CAN2 = 2, CAN3 = 3 };
enum FLEXCAN_RXQUEUE_TABLE { RX_SIZE_2 = 2, RX_SIZE_4 = 4, RX_SIZE_8 = 8, RX_SIZE_16 = 16,
                             RX_SIZE_32 = 32, RX_SIZE_64 = 64, RX_SIZE_128 = 128,
                             RX_SIZE_256 = 256, RX_SIZE_512 = 512, RX_SIZE_1024 = 1024 };
enum FLEXCAN_TXQUEUE_TABLE { TX_SIZE_2 = 2, TX_SIZE_4 = 4, TX_SIZE_8 = 8, TX_SIZE_16 = 16,
                             TX_SIZE_32 = 32, TX_SIZE_64 = 64, TX_SIZE_128 = 128,
                             TX_SIZE_256 = 256, TX_SIZE_512 = 512, TX_SIZE_1024 = 1024 };
enum FLEXCAN_FLTEN { ACCEPT_ALL = 0, REJECT_ALL = 1 };

typedef struct CAN_message_t {
    uint32_t id = 0;
    uint16_t timestamp = 0;
    uint8_t idhit = 0;
    struct {
        bool extended = 0;
        bool remote = 0;
        bool overrun = 0;
        bool reserved = 0;
    } flags;
    uint8_t len = 8;
    uint8_t buf[8] = {0};
    int8_t mb = 0;
    uint8_t bus = 0;
    bool seq = 0;
} CAN_message_t;

typedef void (*_MB_ptr)(const CAN_message_t& msg);

// implemented in sil_hal.cpp
void sil_can_register(int bus, _MB_ptr cb);
int sil_can_firmware_write(int bus, const CAN_message_t& msg);
int sil_can_events(int bus);

template <CAN_DEV_TABLE _bus, FLEXCAN_RXQUEUE_TABLE _rxSize = RX_SIZE_16,
          FLEXCAN_TXQUEUE_TABLE _txSize = TX_SIZE_16>
class FlexCAN_T4 {
public:
    void begin() {}
    void setBaudRate(uint32_t) {}
    void setMaxMB(uint8_t) {}
    void enableFIFO(bool = 1) {}
    void enableFIFOInterrupt(bool = 1) {}
    void setFIFOFilter(FLEXCAN_FLTEN) {}
    void onReceive(_MB_ptr cb) { sil_can_register(_bus, cb); }
    int events() { return sil_can_events(_bus); }
    int write(const CAN_message_t& msg) { return sil_can_firmware_write(_bus, msg); }
};

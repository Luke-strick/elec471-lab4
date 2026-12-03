// Host stand-in for the Seeed MCP2515 driver: RX queue fed by the test, log of sent frames.
#pragma once
#include "Arduino.h"

#define CAN_OK 0
#define CAN_NOMSG 4
#define CAN_FAILTX 5
#define CAN_500KBPS 15
#define MODE_NORMAL 0x00
#define MODE_LOOPBACK 0x40
#define CAN_MAX_CHAR_IN_MESSAGE 8

struct FakeFrame { unsigned long id; uint8_t len; uint8_t data[8]; };
inline std::deque<FakeFrame> fakeCanRx;
inline std::vector<FakeFrame> fakeCanTx;
inline byte fakeCanSendResult = CAN_OK;
inline unsigned long fakeMask[2];
inline unsigned long fakeFilt[6];
inline int fakeMode = -1;

class mcp2515_can {
 public:
  explicit mcp2515_can(byte) {}
  byte begin(uint32_t) { return CAN_OK; }
  byte init_Mask(byte n, byte ext, unsigned long v) { if (ext || n > 1) return 1; fakeMask[n] = v; return 0; }
  byte init_Filt(byte n, byte ext, unsigned long v) { if (ext || n > 5) return 1; fakeFilt[n] = v; return 0; }
  byte setMode(byte m) { fakeMode = m; return 0; }
  byte readMsgBufID(unsigned long *id, byte *len, byte *buf) {
    if (fakeCanRx.empty()) { *len = 0; return CAN_NOMSG; }
    FakeFrame f = fakeCanRx.front();
    fakeCanRx.pop_front();
    *id = f.id;
    *len = f.len;
    for (int i = 0; i < f.len && i < 8; i++) buf[i] = f.data[i];
    return CAN_OK;
  }
  byte sendMsgBuf(unsigned long id, byte, byte, byte len, const byte *buf, bool = true) {
    FakeFrame f = {id, len, {0}};
    for (int i = 0; i < len && i < 8; i++) f.data[i] = buf[i];
    fakeCanTx.push_back(f);
    return fakeCanSendResult;
  }
};

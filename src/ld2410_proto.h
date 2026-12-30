// HLK-LD2410 UART protocol: frame building and parsing. No hardware
// dependency, so it can be tested on a PC.
//
// Report frames (radar -> host, continuously, ~10 per second):
//   F4 F3 F2 F1 | len (2, LE) | type (01 engineering / 02 basic) AA
//   state | moving dist (2) | moving energy | static dist (2) | static energy
//   | detection dist (2) | [engineering data] 55 00 | F8 F7 F6 F5
// Command frames (host -> radar) and their ACKs:
//   FD FC FB FA | len (2, LE) | command (2, LE) | value ... | 04 03 02 01
//   ACK command = command | 0x0100, followed by a 2-byte status (0 = OK).
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace ld2410 {

// Commands
constexpr uint16_t CMD_ENABLE_CONFIG = 0x00FF;
constexpr uint16_t CMD_END_CONFIG = 0x00FE;
constexpr uint16_t CMD_SET_MAX_GATES = 0x0060;   // max gates + no-one duration
constexpr uint16_t CMD_READ_PARAMS = 0x0061;
constexpr uint16_t CMD_SET_SENSITIVITY = 0x0064; // per gate
constexpr uint16_t CMD_READ_FIRMWARE = 0x00A0;

constexpr uint8_t GATES = 9;  // gate 0..8, 0.75 m each by default

enum TargetState : uint8_t { NONE = 0, MOVING = 1, STATIONARY = 2, BOTH = 3 };

struct Target {
  uint8_t state = NONE;
  uint16_t movingDistCm = 0;
  uint8_t movingEnergy = 0;
  uint16_t staticDistCm = 0;
  uint8_t staticEnergy = 0;
  uint16_t detectDistCm = 0;
};

struct Params {
  uint8_t maxMovingGate = 0;
  uint8_t maxStaticGate = 0;
  uint8_t moving[GATES] = {};
  uint8_t stat[GATES] = {};
  uint16_t noOneSeconds = 0;
};

inline uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }

// Builds a command frame into out (needs 12 + valueLen bytes). Returns its length.
inline size_t buildCommand(uint8_t *out, uint16_t cmd, const uint8_t *value, size_t valueLen) {
  static const uint8_t head[] = {0xFD, 0xFC, 0xFB, 0xFA}, tail[] = {0x04, 0x03, 0x02, 0x01};
  size_t n = 0;
  memcpy(out, head, 4);
  n += 4;
  uint16_t len = (uint16_t)(2 + valueLen);
  out[n++] = (uint8_t)len;
  out[n++] = (uint8_t)(len >> 8);
  out[n++] = (uint8_t)cmd;
  out[n++] = (uint8_t)(cmd >> 8);
  if (valueLen) memcpy(out + n, value, valueLen);
  n += valueLen;
  memcpy(out + n, tail, 4);
  return n + 4;
}

// Appends a (2-byte word, 4-byte value) pair, the format of 0x60 and 0x64.
inline size_t putWordValue(uint8_t *out, uint16_t word, uint32_t value) {
  out[0] = (uint8_t)word;
  out[1] = (uint8_t)(word >> 8);
  for (int i = 0; i < 4; i++) out[2 + i] = (uint8_t)(value >> (8 * i));
  return 6;
}

// Parses the payload of a read-parameters ACK (after command + status):
//   AA | N (max gate, 8) | max moving gate | max static gate
//   | moving sensitivity x(N+1) | static sensitivity x(N+1) | no-one duration (2)
inline bool parseParams(const uint8_t *p, size_t len, Params &out) {
  if (len < 4 || p[0] != 0xAA) return false;
  uint8_t n = p[1];
  if (n + 1 > GATES || len < 4 + 2u * (n + 1) + 2) return false;
  out.maxMovingGate = p[2];
  out.maxStaticGate = p[3];
  for (uint8_t g = 0; g <= n; g++) {
    out.moving[g] = p[4 + g];
    out.stat[g] = p[4 + (n + 1) + g];
  }
  out.noOneSeconds = le16(p + 4 + 2 * (n + 1));
  return true;
}

// Byte-by-byte frame parser for the mixed stream of reports and ACKs.
class Parser {
 public:
  enum class Event { None, Report, Ack };

  // Feeds one byte; returns what (if anything) became complete.
  Event feed(uint8_t b) {
    if (pos_ == 0) {
      if (b == 0xF4) kind_ = Kind::Report;
      else if (b == 0xFD) kind_ = Kind::Ack;
      else return Event::None;
      buf_[pos_++] = b;
      return Event::None;
    }
    if (pos_ < 4) {
      const uint8_t *h = kind_ == Kind::Report ? REPORT_HEAD : ACK_HEAD;
      if (b != h[pos_]) {
        pos_ = 0;
        return feed(b);  // could be the start of the next frame
      }
      buf_[pos_++] = b;
      return Event::None;
    }
    buf_[pos_++] = b;
    if (pos_ == 6) {
      payloadLen_ = le16(buf_ + 4);
      if (payloadLen_ < 2 || size_t(6 + payloadLen_ + 4) > sizeof(buf_)) {
        pos_ = 0;  // nonsense length: resync
        badFrames++;
      }
      return Event::None;
    }
    if (pos_ < 6u + payloadLen_ + 4) return Event::None;

    // complete frame
    pos_ = 0;
    const uint8_t *t = kind_ == Kind::Report ? REPORT_TAIL : ACK_TAIL;
    if (memcmp(buf_ + 6 + payloadLen_, t, 4) != 0) {
      badFrames++;
      return Event::None;
    }
    const uint8_t *p = buf_ + 6;
    if (kind_ == Kind::Report) {
      // type, AA, 9 target bytes, ..., 55 00
      if (payloadLen_ < 13 || p[1] != 0xAA || p[payloadLen_ - 2] != 0x55) {
        badFrames++;
        return Event::None;
      }
      target.state = p[2];
      target.movingDistCm = le16(p + 3);
      target.movingEnergy = p[5];
      target.staticDistCm = le16(p + 6);
      target.staticEnergy = p[8];
      target.detectDistCm = le16(p + 9);
      engineering = p[0] == 0x01;
      return Event::Report;
    }
    ackCommand = le16(p);
    ackPayload = p + 2;
    ackPayloadLen = payloadLen_ - 2;
    return Event::Ack;
  }

  // Last report
  Target target;
  bool engineering = false;
  // Last ACK: command word (command | 0x0100) and what follows it (status first)
  uint16_t ackCommand = 0;
  const uint8_t *ackPayload = nullptr;
  size_t ackPayloadLen = 0;

  uint32_t badFrames = 0;

 private:
  enum class Kind { Report, Ack };
  static constexpr uint8_t REPORT_HEAD[4] = {0xF4, 0xF3, 0xF2, 0xF1};
  static constexpr uint8_t REPORT_TAIL[4] = {0xF8, 0xF7, 0xF6, 0xF5};
  static constexpr uint8_t ACK_HEAD[4] = {0xFD, 0xFC, 0xFB, 0xFA};
  static constexpr uint8_t ACK_TAIL[4] = {0x04, 0x03, 0x02, 0x01};

  uint8_t buf_[96];
  size_t pos_ = 0;
  uint16_t payloadLen_ = 0;
  Kind kind_ = Kind::Report;
};

}  // namespace ld2410

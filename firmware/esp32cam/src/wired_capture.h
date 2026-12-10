#ifndef MOTIONBRAIN_WIRED_CAPTURE_H
#define MOTIONBRAIN_WIRED_CAPTURE_H

#include "fresh_capture.h"

namespace camera_wired {
constexpr unsigned BAUD = 460800;
constexpr size_t MAX_JPEG_BYTES = 32768;
constexpr size_t MAX_REQUEST_BYTES = 71;
constexpr uint32_t INPUT_BUDGET_MS = 250;
constexpr uint32_t TX_BUDGET_MS = 1000;

enum class Operation { Identify, Capture, Invalid };
struct Request {
  Operation operation = Operation::Invalid;
  char nonce[33] = {};
  char expectedBoot[33] = {};
};

inline bool lowerHex32(const char* data) {
  for (size_t i = 0; i < 32; ++i) {
    const char c = data[i];
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
  }
  return true;
}

inline bool parse(const char* line, size_t length, Request& request) {
  request = Request{};
  if (length < 38 || memcmp(line, "MB1 ", 4) || line[5] != ' ' || !lowerHex32(line+6)) {
    return false;
  }
  memcpy(request.nonce, line+6, 32);
  if (line[4] == 'I' && length == 38) request.operation = Operation::Identify;
  if (line[4] == 'C' && length == MAX_REQUEST_BYTES && line[38] == ' ' && lowerHex32(line+39)) {
    request.operation = Operation::Capture;
    memcpy(request.expectedBoot, line+39, 32);
  }
  return true;  // 구문 오류도 유효한 요청 nonce에만 묶어서 응답한다.
}

class Input {
 public:
  bool feed(uint8_t byte, uint32_t now, Request& request) {
    if (used_ && now - started_ >= INPUT_BUDGET_MS) discarded_ = true;
    if (byte == '\n') {
      const bool bound = !discarded_ && parse(line_, used_, request);
      used_ = 0;
      discarded_ = false;
      return bound;
    }
    if (!used_) started_ = now;
    if (byte < 32 || byte > 126 || used_ == sizeof(line_)) discarded_ = true;
    if (!discarded_) line_[used_++] = static_cast<char>(byte);
    return false;
  }

 private:
  char line_[MAX_REQUEST_BYTES] = {};
  size_t used_ = 0;
  uint32_t started_ = 0;
  bool discarded_ = false;
};

// The request parser has already validated both halves as lowercase hexadecimal.
inline uint64_t hex16(const char* digits) {
  uint64_t value = 0;
  for (size_t i = 0; i < 16; ++i) {
    const char c = digits[i];
    const unsigned digit = c <= '9' ? c-'0' : c-'a'+10;
    value = (value << 4) | digit;
  }
  return value;
}

struct RequestHistory {
  uint64_t epoch = 0;
  uint64_t lastSequence = 0;

  const char* admit(const Request& request, const char* boot) {
    if (request.operation == Operation::Invalid) return "invalid_request";
    if (request.operation == Operation::Identify) {
      if (epoch == UINT64_MAX) return "epoch_exhausted";
      ++epoch;
      lastSequence = 0;
      return nullptr;
    }
    if (strcmp(request.expectedBoot, boot)) return "boot_mismatch";
    if (!epoch || hex16(request.nonce) != epoch) return "session_mismatch";
    const uint64_t sequence = hex16(request.nonce+16);
    if (sequence <= lastSequence || (!lastSequence && sequence != 1)) return "invalid_sequence";
    // A failed acquisition or transfer still consumes its sequence number.
    lastSequence = sequence;
    return nullptr;
  }
};

inline uint32_t crc32Update(uint32_t accumulator, const uint8_t* data, size_t size) {
  for (size_t i = 0; i < size; ++i) {
    accumulator ^= data[i];
    for (unsigned bit = 0; bit < 8; ++bit) {
      accumulator = (accumulator >> 1) ^ ((accumulator & 1) ? 0xedb88320U : 0U);
    }
  }
  return accumulator;
}

inline size_t frameHeader(char* out, size_t capacity, const char* nonce, int64_t requestedUs,
                          const camera_source::Metadata& source, unsigned discarded,
                          const uint8_t* jpeg, size_t size) {
  if (!out || !capacity || !source.valid || requestedUs <= 0 ||
      source.capturedUs <= static_cast<uint64_t>(requestedUs) || discarded >= camera_fresh::MAX_FRAMES ||
      !jpeg || size < 4 || size > MAX_JPEG_BYTES || jpeg[0] != 0xff || jpeg[1] != 0xd8 ||
      jpeg[size-2] != 0xff || jpeg[size-1] != 0xd9) return 0;
  const int prefix = snprintf(out, capacity, "MB1 F %s %s %llu %llu %llu %u %u",
      nonce, source.bootId, static_cast<unsigned long long>(requestedUs),
      static_cast<unsigned long long>(source.capturedUs), static_cast<unsigned long long>(source.sourceAgeUs),
      discarded, static_cast<unsigned>(size));
  if (prefix < 0 || static_cast<size_t>(prefix) >= capacity) return 0;
  uint32_t crc = crc32Update(0xffffffffU, reinterpret_cast<const uint8_t*>(out), prefix);
  crc = crc32Update(crc, jpeg, size) ^ 0xffffffffU;
  const size_t remaining = capacity - static_cast<size_t>(prefix);
  const int suffix = snprintf(out+prefix, remaining, " %08lx\n", static_cast<unsigned long>(crc));
  return suffix == 10 && static_cast<size_t>(suffix) < remaining ? static_cast<size_t>(prefix+suffix) : 0;
}
}  // namespace camera_wired
#endif

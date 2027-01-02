#ifndef MOTIONBRAIN_FRESH_JPEG_H
#define MOTIONBRAIN_FRESH_JPEG_H
#include <stddef.h>
#include <stdint.h>

namespace camera_fresh {
// OV2640 produces single-scan baseline colour JPEGs. Check the envelope and
// encoded dimensions independently of SDK metadata. The host still decodes.
struct JpegProfile {
  size_t width, height;
  int format;

  static size_t read16(const uint8_t* p) {
    return (static_cast<size_t>(p[0]) << 8) | p[1];
  }

  // Single interleaved baseline scan: each 8x8 block needs at least one
  // Huffman bit for DC and one for AC. This is a lower bound, not a decoder.
  size_t minimumScanBytes(const uint8_t* components) const {
    size_t maxH = 0, maxV = 0, blocks = 0;
    for (size_t i = 0; i < 3; ++i) {
      const uint8_t sampling = components[i * 3 + 1];
      const size_t h = sampling >> 4, v = sampling & 15;
      if (!h || h > 4 || !v || v > 4) return 0;
      if (h > maxH) maxH = h;
      if (v > maxV) maxV = v;
      blocks += h * v;
    }
    if (blocks > 10) return 0;
    const size_t columns = (width + 8 * maxH - 1) / (8 * maxH);
    const size_t rows = (height + 8 * maxV - 1) / (8 * maxV);
    return (columns * rows * blocks + 3) / 4;
  }

  template <typename Frame>
  bool matches(const Frame& frame) const {
    const uint8_t* p = frame.buf;
    if (static_cast<int>(frame.format) != format || !width || !height ||
        frame.width != width || frame.height != height || !p || frame.len < 4 ||
        p[0] != 0xff || p[1] != 0xd8) return false;
    const size_t end = frame.len - 2;
    if (p[end] != 0xff || p[end + 1] != 0xd9) return false;
    bool quantization = false, huffman = false, restarts = false;
    size_t minimum = 0;
    size_t pos = 2;
    while (end - pos >= 4) {
      if (p[pos++] != 0xff) return false;
      const uint8_t marker = p[pos++];
      const size_t length = read16(p + pos);
      if (length < 2 || length > end - pos) return false;
      if (marker == 0xc0) {
        if (minimum || length != 17 || p[pos + 2] != 8 || p[pos + 7] != 3 ||
            read16(p + pos + 3) != height || read16(p + pos + 5) != width) return false;
        minimum = minimumScanBytes(p + pos + 8);
        if (!minimum) return false;
      } else if (marker == 0xdb) {
        if (length < 67) return false;
        quantization = true;
      } else if (marker == 0xc4) {
        if (length < 20) return false;
        huffman = true;
      } else if (marker == 0xdd) {
        if (length != 4) return false;
        restarts = read16(p + pos + 2) != 0;
      } else if (marker == 0xda) {
        if (!minimum || !quantization || !huffman || length != 12 || p[pos + 2] != 3) return false;
        pos += length;
        // Every interval must contain scan data. An unescaped marker other
        // than a declared restart (including an early EOI) ends our contract.
        size_t bytes = 0, intervalStart = 0;
        uint8_t expected = 0xd0;
        while (pos < end) {
          if (p[pos++] == 0xff) {
            if (pos == end) return false;
            const uint8_t next = p[pos++];
            if (next != 0) {
              if (!restarts || next != expected || bytes == intervalStart) return false;
              expected = next == 0xd7 ? 0xd0 : next + 1;
              intervalStart = bytes;
              continue;
            }
          }
          ++bytes;  // ff 00 is one data byte.
        }
        return bytes > intervalStart && bytes >= minimum;
      } else if (marker != 0xfe && (marker < 0xe0 || marker > 0xef)) {
        return false;
      }
      pos += length;
    }
    return false;
  }
};
}
#endif

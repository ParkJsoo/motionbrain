#ifndef MOTIONBRAIN_WIRED_CAPTURE_ESP32_H
#define MOTIONBRAIN_WIRED_CAPTURE_ESP32_H

#include <Arduino.h>
#include <driver/uart.h>
#include <esp_wifi.h>
#include "esp_camera.h"
#include "esp_timer.h"
#include "bounded_response_write.h"
#include "wired_capture.h"

namespace camera_wired {
class CapturePort {
 public:
  uint32_t requests = 0;
  uint32_t completed = 0;
  uint32_t failed = 0;

  void begin() {
    Serial.flush();
    Serial.updateBaudRate(BAUD);
    uart_flush_input(UART_NUM_0);
  }

  void poll(const char* boot, camera_fresh::JpegProfile profile) {
    for (size_t count = 0; count <= MAX_REQUEST_BYTES && Serial.available(); ++count) {
      const int byte = Serial.read();
      Request request;
      if (byte < 0) return;
      if (!input_.feed(static_cast<uint8_t>(byte), millis(), request)) continue;
      const bool capture = request.operation == Operation::Capture;
      if (capture) ++requests;
      const char* rejection = history_.admit(request, boot);
      if (rejection) {
        if (capture) ++failed;
        sendError(request.nonce, rejection);
      } else if (capture) {
        if (sendCapture(request.nonce, boot, profile)) ++completed;
        else ++failed;
      } else {
        sendIdentity(request.nonce, boot, history_.epoch);
      }
      return;  // Give the HTTP server a turn before another UART request.
    }
  }

 private:
  Input input_;
  RequestHistory history_;

  static bool send(const void* data, size_t size, uint32_t started) {
    size_t written;
    // Serial uses UART0 with its default zero-sized TX ring. Only queue what
    // the hardware FIFO accepts; a partially written frame gets no new header.
    return camera_http::writeBounded(static_cast<const uint8_t*>(data), size, 128,
        started, TX_BUDGET_MS, written,
        [](const uint8_t* part, size_t count) -> camera_http::SendResult {
          const int n = uart_tx_chars(UART_NUM_0, reinterpret_cast<const char*>(part), count);
          return {n > 0 ? static_cast<size_t>(n) : size_t{0}, n == 0};
        }, []() { return millis(); }, []() { delay(1); });
  }

  static void sendError(const char* nonce, const char* reason) {
    char line[112];
    const int n = snprintf(line, sizeof(line), "MB1 E %s %s\n", nonce, reason);
    if (n > 0 && static_cast<size_t>(n) < sizeof(line)) send(line, n, millis());
  }

  static void sendIdentity(const char* nonce, const char* boot, uint64_t epoch) {
    uint8_t mac[6];
    if (esp_wifi_get_mac(WIFI_IF_STA, mac) != ESP_OK) {
      sendError(nonce, "mac_unavailable");
      return;
    }
    char line[112];
    const int n = snprintf(line, sizeof(line), "MB1 I %s %s %02x%02x%02x%02x%02x%02x %016llx\n",
        nonce, boot, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
        static_cast<unsigned long long>(epoch));
    if (n > 0 && static_cast<size_t>(n) < sizeof(line)) send(line, n, millis());
  }

  static bool sendCapture(const char* nonce, const char* boot, camera_fresh::JpegProfile profile) {
    const int64_t requested = esp_timer_get_time();
    camera_fresh::Result selection;
    camera_fb_t* frame = camera_fresh::acquire<camera_fb_t>(boot, requested, selection, profile,
        []() { return esp_camera_fb_get(); }, [](camera_fb_t* fb) { esp_camera_fb_return(fb); },
        []() { return esp_timer_get_time(); }, []() { return true; }, []() { delay(1); });
    if (!frame) {
      sendError(nonce, selection.error ? selection.error : "capture_failed");
      return false;
    }
    const auto source = camera_source::identify(boot, frame->timestamp.tv_sec,
                                                 frame->timestamp.tv_usec, esp_timer_get_time());
    char header[192];
    const size_t length = frame->format == PIXFORMAT_JPEG
        ? frameHeader(header, sizeof(header), nonce, requested, source, selection.discarded, frame->buf, frame->len)
        : 0;
    const uint32_t started = millis();
    const bool sent = length && send(header, length, started) && send(frame->buf, frame->len, started);
    esp_camera_fb_return(frame);
    if (!length) sendError(nonce, "invalid_frame");
    return sent;
  }
};
}  // namespace camera_wired
#endif

#pragma once

#include <Arduino.h>
#include <WebServer.h>
#include <stdint.h>

// Arduino WebServer keeps one accepted client while waiting up to 5 s for
// its first HTTP byte. An idle browser connection can therefore starve even
// STOP/status requests. Bound only that empty-client phase; parsing, routes,
// authentication and motor leases remain the responsibility of their owners.
class IdleConnectionWebServer : public ::WebServer {
public:
  static constexpr uint32_t FIRST_BYTE_WAIT_MS = 500;
  explicit IdleConnectionWebServer(uint16_t port) : ::WebServer(port) {}

  void handleClient() override {
    if (_currentStatus == HC_WAIT_READ && _currentClient.connected() &&
        _currentClient.available() == 0 &&
        static_cast<uint32_t>(millis() - _statusChange) >= FIRST_BYTE_WAIT_MS) {
      _currentClient.stop();
      ++idleConnectionReleases_;
    }
    // The base implementation clears the disconnected client's context.
    // The next loop accepts the next client without closing the listener.
    ::WebServer::handleClient();
    // An aborted multipart parse can leave _postArgs ahead of the next
    // request in WebServer::arg(name). A complete parse already freed it.
    if (_currentStatus == HC_NONE && _postArgs) {
      delete[] _postArgs;
      _postArgs = nullptr;
      _postArgsLen = 0;
    }
  }

  uint32_t idleConnectionReleases() const { return idleConnectionReleases_; }

  // WebServer는 TCP_NODELAY 상태에서 헤더와 본문을 따로 쓴다.
  // 짧은 제어 응답은 SDK의 헤더를 유지하면서 WiFiClient::write를 한 번만 호출한다.
  void sendControlJson(int code, const String& json) {
    if (json.length() > 1200 || _contentLength != CONTENT_LENGTH_NOT_SET || _chunked) {
      ::WebServer::send(code, "application/json", json);
      return;
    }
    String response;
    _prepareHeader(response, code, "application/json", json.length());
    if (!response.length()) return;
    // 결합용 메모리가 부족한 경우에만 원래의 분리 쓰기로 돌아간다.
    // 부분 전송 후에는 응답을 처음부터 다시 쓰지 않는다.
    const bool joined = response.concat(json);
    const size_t sent = _currentClientWrite(response.c_str(), response.length());
    if (!joined && sent == response.length()) sendContent(json);
  }

private:
  uint32_t idleConnectionReleases_ = 0;
};

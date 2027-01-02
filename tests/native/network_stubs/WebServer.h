#pragma once
#include <stdint.h>
#include <memory>
#include <string>
#include <vector>
#include <Arduino.h>
constexpr size_t CONTENT_LENGTH_NOT_SET = static_cast<size_t>(-2);
struct String : std::string {
  using std::string::string;
  using std::string::operator=;
  bool failConcat = false;
  bool concat(const String& other) {
    if (failConcat) return false;
    append(other);
    return true;
  }
};
enum HTTPClientStatus { HC_NONE, HC_WAIT_READ, HC_WAIT_CLOSE };
struct ClientState { bool connected = true; int bytes = 0; int stops = 0; bool partialForm = false; };
class WiFiClient {
public:
  std::shared_ptr<ClientState> value;
  bool connected() const { return value && value->connected; }
  int available() const { return value ? value->bytes : 0; }
  void stop() { if (value) { value->connected = false; ++value->stops; } }
};
// Minimal transport double; production adapter is compiled unchanged against
// this interface. Real SDK compatibility is separately checked by the build.
class WebServer {
public:
  explicit WebServer(uint16_t) {}
  virtual ~WebServer() = default;
  int handled = 0;
  int polls = 0;
  std::string headers;
  std::vector<std::string> writes;
  bool failConcat = false;
  size_t writeLimit = SIZE_MAX;
  void send(int code, const char* type, const String& body) {
    String header;
    _prepareHeader(header, code, type, body.length());
    _currentClientWrite(header.c_str(), header.length());
    if (body.length()) sendContent(body);
  }
  std::vector<std::shared_ptr<ClientState>> pending;
  virtual void handleClient() {
    ++polls;
    if (_currentStatus == HC_NONE && !pending.empty()) {
      _currentClient.value = pending.front(); pending.erase(pending.begin());
      _currentStatus = HC_WAIT_READ; _statusChange = millis();
    }
    if (_currentStatus == HC_WAIT_READ && _currentClient.connected() && _currentClient.available()) {
      if (_currentClient.value->partialForm) {
        // SDK: multipart parsing failed after one field, before the cleanup block.
        _postArgs = new RequestArgument[1];
        _postArgsLen = 1;
      } else {
        ++handled;
        staleFieldsSeen += _postArgsLen;
      }
      _currentClient.value.reset(); _currentStatus = HC_NONE;
    } else if (!_currentClient.connected()) {
      _currentClient.value.reset(); _currentStatus = HC_NONE;
    }
  }
  int staleFieldsSeen = 0;
protected:
  size_t _contentLength = CONTENT_LENGTH_NOT_SET;
  bool _chunked = false;
  void _prepareHeader(String& header, int code, const char* type, size_t length) {
    header = "HTTP/1.1 " + std::to_string(code) + "\r\nContent-Type: " + type +
      "\r\nContent-Length: " + std::to_string(length) + "\r\n" + headers + "Connection: close\r\n\r\n";
    headers.clear();
    header.failConcat = failConcat;
  }
  size_t _currentClientWrite(const char* data, size_t length) {
    size_t n = length < writeLimit ? length : writeLimit;
    writes.emplace_back(data, n);
    return n;
  }
  void sendContent(const String& body) { _currentClientWrite(body.c_str(), body.length()); }
  struct RequestArgument {};
  RequestArgument* _postArgs = nullptr;
  int _postArgsLen = 0;
  WiFiClient _currentClient;
  HTTPClientStatus _currentStatus = HC_NONE;
  unsigned long _statusChange = 0;
};

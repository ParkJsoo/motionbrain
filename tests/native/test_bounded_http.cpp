// 실제 V2 핸들러, 실행기와 드라이버를 가짜 주변장치·디코딩된 HTTP 필드에 연결한다.
#include "bounded_http_fixture.inc"
#include "control/numeric_validation.h"
#include <iostream>
#include <sstream>

struct HttpString : String {
  HttpString() = default;
  HttpString(const char* s) : String(s) {}
  HttpString(const std::string& s) { value = s; }
  size_t length() const { return value.size(); }
  bool operator==(const char* s) const { return !strcmp(c_str(), s); }
  bool operator!=(const char* s) const { return !(*this == s); }
};
struct WebServer {
  std::vector<std::pair<HttpString, HttpString>> fields, stale;
  int status = 0;
  std::string body;
  int args() const { return fields.size(); }
  bool hasArg(const char* name) const {
    for (const auto& p : stale) if (p.first.value == name) return true;
    for (const auto& p : fields) if (p.first.value == name) return true;
    return false;
  }
  HttpString arg(const char* name) const {
    for (const auto& p : stale) if (p.first.value == name) return p.second;
    for (const auto& p : fields) if (p.first.value == name) return p.second;
    return "";
  }
  HttpString arg(int i) const { return fields.at(i).second; }
  HttpString argName(int i) const { return fields.at(i).first; }
  void send(int code, const char*, const String& json) { status = code; body = json.value; }
  void sendControlJson(int code, const String& json) { send(code, "application/json", json); }
};
struct ActionHttp {
  WebServer server_;
  bool requireCommandAuth() { return true; }
  void sendErrorJson(int code, const char*) { server_.send(code, "application/json", "{}"); }
  void handleAction();
  void handleActionStatus();
  void handleActionCancel(bool planned);
};
static size_t copyHttpField(char* dest, const char* source, size_t size) {
  return snprintf(dest, size, "%s", source);
}
#define String HttpString
#define strlcpy copyHttpField
#include "bounded_http_handlers.inc"
#undef strlcpy
#undef String

int main() {
  assert(motorControl.init());
  systemState.state = SystemState::IDLE;
  shoulderAngleSensor.angle = 220.f;
  shoulderAngleSensor.sampleAt = nowMs;
  shoulderAngleController.init(&systemState, &robotArm, &motorControl, &safetyMonitor, &shoulderAngleSensor);
  BoundedActions::init();
  assert(BoundedActions::beforeLegacyCommand(CommandType::ARM));
  systemState.state = SystemState::ARMED;
  std::string line;
  while (std::getline(std::cin, line)) {
    ActionHttp http;
    std::istringstream input(line);
    std::string op, field;
    std::getline(input, op, '\t');
    while (std::getline(input, field, '\t')) {
      const size_t sep = field.find('=');
      assert(sep != std::string::npos);
      std::string value = field.substr(sep+1);
      if (!value.compare(0, 5, "@boot")) value.replace(0, 5, BoundedActions::outputBootId());
      if (field[0] == '!') http.server_.stale.emplace_back(field.substr(1, sep-1), value);
      else http.server_.fields.emplace_back(field.substr(0, sep), value);
    }
    if (op == "submit") http.handleAction();
    else if (op == "get") http.handleActionStatus();
    else http.handleActionCancel(op == "stop");
    motorControl.update();
    std::cout << "[" << http.server_.status << "," << http.server_.body << ","
              << BoundedActions::executor()->registry().count() << "," << writes.size() << ","
              << motorControl.hasPendingOutput() << "]\n";
    nowMs += 5;
  }
}
